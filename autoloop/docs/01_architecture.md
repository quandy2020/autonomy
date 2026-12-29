# 系统架构

## 1. 端云总架构

`autoloop` 由 **公共层（`common`）**、**机器人端（`robot`）** 和 **云端（`cloud`）** 三部分构成。机上侧以旁路模式运行，断网或采集异常时不影响机器人既有导航与控制任务；云端侧以离线流水线运行，确保只有通过版本四元组与哈希校验的数据进入训练与发布。

```mermaid
flowchart LR
  subgraph Robot["机器人端 (autoloop/robot)"]
    SUB["旁路订阅 (L1)"] --> BUF["RollingBuffer / RingBuffer"]
    BUF --> TRG["TriggerEngine & EpisodeTracker"]
    TRG --> REC["autoloop.recorder (L0-L6)"]
    TRG --> DA["data_agent (快照/上传队列)"]
    SAF["SafetyMonitor (L4 独立进程)"] -.->|仅置位| LATCH["SafetyLatch"]
    MS["model_sync (原子切换 current)"]
  end

  subgraph Cloud["云端流水线 (autoloop/cloud)"]
    ING["ingestion (哈希/四元组/去重)"] --> CONV["conversion (MCAP -> LeRobot)"]
    CONV --> GOV["governance (成功/失败/人审)"]
    GOV --> DS["datasets (训练/回归集)"]
    DS --> TRN["training & simulation"]
    TRN --> PUB["publishing (模型发布)"]
    DIAG["diagnostics & observability"]
  end

  REC -->|manifest + mcap + sidecar| ING
  DA -->|断点续传| ING
  PUB -->|artifact + version| MS
  ING -.->|未准入| DIAG
```

---

## 2. 三大核心不变量

| 不变量 | 实现约束 | 违反后果 |
|---|---|---|
| **旁路隔离** | 订阅一律使用 `RawMessage` + `BEST_EFFORT` + `KEEP_LAST`；录制/安全进程**绝不发布 `/cmd_vel`** | 采集 I/O 或队列抖动会反压控制回路 |
| **四元组准入** | `policy_version`、`env_version`、`git_sha`、`seed` 任一为空、纯空白或占位符（`unknown`/`none`/`null`/`unset`），则 `admitted=false`，数据路由至 `diagnostics/` 且禁止入训练/上传 | 不可复现的脏数据污染训练与回归评测 |
| **安全只闩锁** | L4 `SafetyMonitor` 检测到超速、平面合速度越界或 `NaN/Inf` 指令时，**仅原子置位 `SafetyLatch` 并落盘哈希链**，实际制动由既有监控 MRM 负责 | 多处同时发刹车指令引发控制打架 |

---

## 3. L0–L6 分层模型

机上证据链主进程 `autoloop.recorder`（以及与之配套的 `data_agent`）按 **L0–L6** 七层组织，既可在线旁路录制，也可离线重跑整条证据链：

| 层级 | 定位 | 核心模块 | 关键能力 |
|---|---|---|---|
| **L0** | 基础与确定性 | `clock`、`version_tuple`、`episode`、`value_tier` | `DualClock`（monotonic + 偏移校正 UTC）、四元组准入、Episode 生命周期与关闭原因、P0–P3 分级抽样 |
| **L1** | 旁路采集与落盘 | `subscriber`、`rolling_buffer`、`trigger`、`signals`、`mcap_writer`、`recorder` | 零重编码原始字节订阅、时间窗+字节预算（`buffer_max_bytes`）缓冲、多源触发与冷却防抖、append-only MCAP 与 `RecoverMcap` 崩溃恢复 |
| **L2** | 因果图与根因 | `event_graph`、`root_cause`、`observation` | 按时间排序的事件图与有向因果边（前置触发 `trigger -> bt`）、BFS 最短跳数根因排序与历史重跑（re-roll）、强制绑定 `evidence_node_id` 的观测门禁 |
| **L3** | 行为树归因 | `bt_attribution` | 识别 BT 失败上抛链（500ms 传播窗），穿透 `NavigateTo`/`Sequence`/`Fallback`/`RecoveryNode` 容器定位根因叶子节点 |
| **L4** | 安全与防篡改 | `hash_chain`、`safety_monitor`、`safety_latch` | 长度前缀规范化 SHA-256 哈希链（覆盖完整时间与四元组）、原子落盘、独立安全进程拦截 `NaN/Inf` 与合速度越界并原子置位闩锁 |
| **L5** | 机队指标与门禁 | `metrics` | 聚合机队 `episodes.jsonl` 计算 MPS/MPD、P95/P99 延迟、最差 5% 成功率、归因覆盖率，输出 `gate/latest.json` |
| **L6** | 回放与裁决 | `replay`、`player`、`pipeline` | `open_loop` / `mid_stack` / `sensor_in` / `--hil`（强制 `HIL_ARMED=1` + 闩锁检查）回放、多分量 `vx,wz` 动作匹配、`bit_exact` 裁决与 `overlay.json` |

---

## 4. 系统边界

| 相邻系统 | 交互方式 | 职责边界 |
|---|---|---|
| `autonomy` | 通过 `autolink` 通道只读观测 | `autonomy` 负责感知/定位/规划/控制；`autoloop` 不修改控制逻辑 |
| `autolink` | 复用消息传输、时间、文件与环境封装 | 传输与调度由 `autolink` 提供，`autoloop/common` 仅做薄转发 |
| `automsgs` | 复用同一套 Protobuf 消息定义 | `signals` 仅在触发/转换时按需解析，主路径写原始字节 |
| `autoviz` | 读取 `*.sidecar.json` 与 `*.overlay.json` | Evidence 面板共享时间轴游标展示事件图、BT 归因、观测写回与回放对比 |
| `benchmark` | 共享评测思路与回归集 | `benchmark` 构造离线评测场景；`autoloop` 闭环回收现场真实数据 |

---

## 5. 机上落盘目录结构

默认根目录取 `AUTOLOOP_RECORD_ROOT`（未设则 `$HOME/.autoloop/records`，无 `HOME` 回退 `/tmp/autoloop/records`）：

```text
<record_root>/
├── episodes/                       # admitted=true 的合法 episode（可上传/进训练）
│   ├── <episode_id>.mcap           # append-only 原始消息容器（含 autonomy.evidence 元数据）
│   ├── <episode_id>.sidecar.pb     # L2-L6 完整二进制证据侧车
│   ├── <episode_id>.sidecar.json   # autoviz Evidence 面板可读 JSON（含 graph_edges/missing_fields）
│   ├── <episode_id>.manifest.json  # 上传策略、优先级与准入清单（上传时最后原子提交）
│   ├── <episode_id>.overlay.json   # L6 回放裁决对比结果
│   └── <episode_id>.observations.jsonl  # 人工/工具写回的观测（必须绑定 evidence_node_id）
├── diagnostics/                    # admitted=false（四元组不全）排障池，严禁进训练
├── metrics/
│   └── episodes.jsonl              # 机队级历史指标流水
├── gate/
│   └── latest.json                 # L5 最新发布门禁快照（含 publish_allowed、p95/p99、worst5）
└── safety/
    └── chain.bin                   # L4 SHA-256 防篡改安全事件哈希链（原子落盘）
```
