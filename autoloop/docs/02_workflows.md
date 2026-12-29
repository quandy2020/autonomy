# 核心流程

## 1. 端云数据闭环主流程

```mermaid
flowchart TD
  A["1. 机上旁路采集 (L1)"] --> B["2. 触发与 Episode 封口 (L0/L1)"]
  B --> C{"四元组是否齐全?"}
  C -- 否 --> D["落盘 diagnostics/ (仅排障)"]
  C -- 是 --> E["落盘 episodes/ + 跑 L2-L6 侧车"]
  E --> F["3. 按 P0-P3 策略原子上传"]
  F --> G["4. 云端入库 Validate + 原子归档"]
  G --> H["5. MCAP -> LeRobot 转换 (保留溯源字段)"]
  H --> I["6. 云端治理 (成功池 / 失败池 / 人审)"]
  I --> J["7. 数据集构建 & 离线训练 / 仿真回归"]
  J --> K["8. 发布模型产物"]
  K --> L["9. model_sync 原子拉取并切换 current"]
  L -.->|下一轮运行| A
```

---

## 2. 机上采集、触发与落盘流程

### 2.1 热路径（每次收到通道消息）

1. `BypassSubscriber` 以 `BEST_EFFORT` + `KEEP_LAST` 收到 `RawMessage`，按通道角色预先打上 `SampleFlag` 位掩码（热路径不反复做字符串匹配）。
2. 首帧附带一次 `proto_desc`（通过 `std::atomic<bool>` 保证多线程回调下仅发送一次）。
3. `Clock` 将消息 `monotonic_ns` 校正为对应的 `wall_utc_ns`（消除历史样本双时钟偏移）。
4. `Recorder::HandleSample` 按 `SampleFlag` 仅对关心的通道做轻量解析：
   - `kSampleGoal`：打开新 episode 窗口。
   - `kSampleBt`：更新 `EpisodeTracker` 状态机，并送 `TriggerEngine::OnBtStatus`。
   - `kSampleOdom` / `kSamplePlan`：更新 `PathTracker`，计算横向偏离并送 `OnPathDeviation`（带 1s 冷却）。
   - `kSampleCost`：基于历史基线窗口（避免当前尖峰自污染均值/方差）判定 `TRIGGER_COST_SPIKE`（带 1s 冷却）。
   - `kSampleCmdVel`：提取 `ActionEvent` 存入有界队列供 L6 对比。
   - `kSampleTeleop` / `kSampleFeedback`：检测人工接管、任务失败/取消、定位质量跌破下限（含 `0.0` 完全丢失）。
5. 样本推入 `RollingBuffer`（同时受 `buffer_sec` 时间窗与 `buffer_max_bytes` 字节上限约束）。

### 2.2 触发与封口

- **非 `full_dump` 模式**：当 BT 根节点到达 `SUCCESS`/`FAILURE`、进入 `recover` 或任务反馈失败时关闭 episode；若仅触发异常但未关闭，则增量将 `RollingBuffer` 刷入 `.mcap` 并 `Flush()`。
- **`full_dump` 会话模式**：启动即打开单个会话 episode，按 `flush_period_sec` 周期刷盘；仅在 `Shutdown()` 时封口。
- **优先级分类（`TriggerEngine::Classify`）**：遍历全部触发器取最高优先级：
  - **P0（立即上传 + 写 Hazard Pointer）**：`ESTOP`、`BT_RECOVER`、`TASK_FAILURE`，或无触发器但任务未成功。
  - **P1（上传，标记非专家示范）**：`TAKEOVER`（人工接管）。
  - **P2（按 `p2_sample_rate` 确定性抽样，设 `0` 可关闭）**：`COST_SPIKE`、`PATH_DEVIATE`、`CHANNEL_TIMEOUT`。
  - **P3（按 `p3_sample_rate` 分层抽样）**：任务成功（`close_reason == "SUCCESS"`）且无异常触发。

---

## 3. L1 → L6 离线证据流水线（`RunEvidencePipeline`）

```mermaid
flowchart LR
  IN["EpisodeBundle (Header/Triggers/BT/Obs/Actions/Safety)"] --> G["L2 BuildEventGraph"]
  G --> RC["L2 RankRootCauses (BFS)"]
  IN --> OBS["L2 AcceptObservation"]
  IN --> BT["L3 AttributeBtFailure (穿透容器)"]
  IN --> HC["L4 SafetyHashChain 校验/签名"]
  IN --> REP["L6 Factual / Interventional / Pending Replay"]
  BT --> MET["L5 MetricFromSidecar + ComputeMetrics"]
  RC --> GATE["L5 EvaluateGate"]
  HC --> GATE
  REP --> GATE
  MET --> GATE
  GATE --> OUT["EpisodeSidecar + gate/latest.json"]
```

关键规则：
- **L2 因果方向**：若触发器早于最近 BT 节点（`t_trigger < t_bt`），连边为 `trigger -> bt`，使前置异常成为失败节点的前驱，可被 BFS 根因排序捕获；否则连 `bt -> trigger`。
- **L2 观测门禁**：`Observation` 必须包含非空白 `description` 且至少绑定一个非空白 `evidence_node_id`，否则丢弃。
- **L3 失败归因**：若最后一个 `FAILURE` 是 `NavigateTo`/`Sequence`/`Fallback`/`RecoveryNode` 等容器节点，则在 500ms 窗口内向前穿透至真正失败的叶子节点。
- **L4 哈希链**：若输入事件已从创世哈希签名，直接 `Verify` 保留原链；否则顺序签名并校验。
- **L5 发布门禁**：同时满足 `history_regression_ok`、`root_cause_reroll_ok`、`attribution_coverage_ok`、`safety_ok`、`replay_ok` 才允许发布（`passed=true`）。

---

## 4. 回放与裁决流程（L6）

1. **选择回放剖面**（优先级：`--hil` > `--sensors-only` > `--profile`）：
   - `open_loop`：全量回放所有话题（含 `/cmd_vel`），用于离线动作比对。
   - `mid_stack`（`--sensors-only` 别名）：跳过 `/cmd_vel`，让在线规划/控制栈重新生成动作（默认 SIL）。
   - `sensor_in`：跳过 `/cmd_vel`、`/plan`、行为树、任务与感知结果，从传感器原始输入重跑全栈。
   - `--hil`：强制校验 `HIL_ARMED=1` 且 `SafetyLatch` 未置位，以 `1x` 速率执行 `sensor_in` 回放。
2. **动作裁决（`verdict`）**：
   - 从录制与回放 MCAP 提取 `/cmd_vel` 动作序列（`vx,wz`）。
   - `Factual` 模式要求 `bit_exact`（长度与每条 `type`/`target`/`params` 完全一致）且 `action_match >= threshold`。
   - `Interventional` 模式要求 `improved == true` 且所有逗号分隔数值分量（如 `vx` 与 `wz`）均在容差内匹配。
   - 输出 `overlay.json` 供 CI 门禁与 `autoviz` 叠加查看。

---

## 5. 上传、云端入库与模型原子回灌流程

1. **边侧上传**：`upload`（或 `data_agent/uploader`）仅复制 `admitted=true && upload=true` 的 episode；所有文件通过 `.tmp` + 原子 `rename` 落盘，且 `.manifest.json` 最后提交，保证下游消费者不会读到半成品。
2. **云端校验与归档**：`RecordReceiver::Validate` 校验 `sidecar.pb`、`episode_id`/`robot_id` 溯源字段、四元组准入以及 `snapshot.mcap` 的 SHA-256（拒绝空哈希）；`ArchiveStore::Put` 校验 `episode_id` 防路径穿越，通过临时目录原子切换入库。
3. **格式转换**：边侧 `autoloop.recorder convert` 与云端 `autoloop-convert` 将 MCAP 转为 LeRobot v2.1 格式，按时间戳稳定排序对齐里程计与动作，并在每条记录写入 `episode_id`、`robot_id`、`content_sha256` 供反查。
4. **模型回灌**：`ModelSync::Sync` 先由 `FetchModel` 原子拷贝模型到缓存，再由 `LocalRegistry::SwitchTo` 校验版本名防路径穿越、记录 `previous` 并原子切换 `current`；异常时可调用 `LocalRegistry::Rollback()` 一键回退。
