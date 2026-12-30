# 使用与运维指南

## 1. 构建

在 `autoloop/` 目录下使用 CMake 预设构建：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure

# 安装 SDK、动态库、CLI、conf、launch 与训练脚本至目标前缀
cmake --install build --prefix /opt/autoloop
```

常用 CMake 选项：
- `-DBUILD_TESTING=ON`（默认 `ON`）：编译单元测试。
- `-DAUTOLOOP_BUILD_RECORDER=ON`（默认 `ON`）：开关 `autoloop.recorder` 目标。
- 从主仓库根联编时，`automsgs` 与 `autolink` 自动经由 `cmake/WorkspaceDeps.cmake` 解析。

---

## 2. 环境变量与配置预设

### 2.1 必配与常用环境变量

| 变量 | 作用 | 默认 / 备注 |
|---|---|---|
| `AUTOLOOP_POLICY_VERSION` | 版本四元组：策略版本 | 回退 `AUTONOMY_POLICY_VERSION` / `AUTONOMY_SOFTWARE_VERSION` |
| `AUTOLOOP_ENV_VERSION` | 版本四元组：环境版本 | 回退 `AUTONOMY_ENV_VERSION` |
| `AUTOLOOP_GIT_SHA` | 版本四元组：代码提交 SHA | 回退 `AUTONOMY_GIT_SHA` / 编译宏 `AUTOLOOP_GIT_SHA` |
| `AUTOLOOP_SEED` | 版本四元组：随机种子 | 回退 `AUTONOMY_SEED` |
| `AUTOLOOP_RECORD_ROOT` | 录制产物根目录 | 默认 `$HOME/.autoloop/records`，无 `HOME` 回退 `/tmp/autoloop/records` |
| `AUTOLOOP_SAFETY_LATCH_PATH` | 安全闩锁文件路径 | 默认 `$XDG_RUNTIME_DIR/autonomy/safety_latch` 或 `$HOME/.autonomy/runtime/safety_latch` |
| `AUTOLOOP_LOG_ROOT` | P0 危急事件指针输出根目录 | 设置后 P0 事件会写入 `events/recorder_<id>/manifest.json` |
| `HIL_ARMED` | HIL 硬件在环回放解锁开关 | **必须显式设为 `1` 且实机轮子/执行器已隔离才允许 `--hil`** |

> 四元组任意字段为空、纯空白或为 `unknown`/`none`/`null`/`unset` 时，`admitted=false`，数据自动进入 `diagnostics/`。

### 2.2 关键录制参数（`recorder.pb.txt`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `buffer_sec` | `30.0` | 触发前滚动窗口时长（秒） |
| `buffer_max_bytes` | `0`（不限） | 滚动缓冲载荷字节上限；高带宽相机/点云场景建议显式限制防 OOM |
| `full_dump` | `false` | 会话级全量录制开关（开启后保留所有 P2/P3 并周期刷盘） |
| `flush_period_sec` | `1.0` | `full_dump` 模式下周期 `Flush()` 间隔（秒） |
| `path_deviate_m` | `0.5` | 路径横向偏离触发阈值（米，带 1s 冷却） |
| `cost_spike_sigma` | `3.0` | 控制器 Cost 尖峰 Z-score 阈值（基于历史基线，带 1s 冷却） |
| `localization_quality_floor` | `0.3` | 定位质量下限（含 `0.0` 完全丢失，边沿触发 `TASK_FAILURE`） |
| `max_cmd_vx` / `max_cmd_wz` | `2.0` / `2.0` | L4 安全监控线速度（平面合速度 `hypot(vx, vy)`）与角速度上限 |

三档 `data_agent` 预设：
- `conservative.yaml`：2 秒窗口、2048 样本
- `aggressive.yaml`：4 秒窗口、8192 样本
- `minimal.yaml`：1 秒窗口、512 样本

---

## 3. 启动方式（`autolink` Launch 与 `systemd`）

推荐使用 `autolink launch start/stop` 启动（详见 `launch/README.md`）：

| Launch 文件 | 路径 | 用途 |
|---|---|---|
| `autoloop.launch` | `launch/autoloop.launch` | 端侧完整双进程（L1 旁路录制 + 独立安全监控） |
| `recorder.launch` | `launch/recorder.launch` | 仅启动旁路录制（`conf/recorder.pb.txt`） |
| `recorder_full.launch` | `launch/recorder_full.launch` | 测试会话全量录制（`conf/recorder_full.pb.txt`） |
| `safety.launch` | `launch/safety.launch` | 仅启动独立安全监控（`conf/recorder_safety.pb.txt`） |
| `replay.launch` | `launch/replay.launch` | 离线 SIL 回放（`AUTOLOOP_REPLAY_MCAP`） |
| `cloud_convert.launch` | `launch/cloud_convert.launch` | 离线 MCAP → LeRobot v2.1 二进制 Parquet/MP4 转换 |
| `cloud_pipeline.launch` | `launch/cloud_pipeline.launch` | 云端 L2–L6 常驻闭环服务（HTTP/mTLS、`/review` 复核台、`/metrics`、`/models`） |

生产单机/服务器亦可直接安装 `deploy/systemd/` 中的 `autoloop-recorder.service`、`autoloop-safety.service`、`autoloop-cloud.service`，并挂载 `deploy/prometheus_alerts.yml` 与 `deploy/k8s/train-lerobot-job.yaml`。

---

## 4. CLI 命令参考

### 4.1 机上录制与安全

```bash
# 1. 导出版本四元组
export AUTOLOOP_POLICY_VERSION=policy_v1
export AUTOLOOP_ENV_VERSION=sim_office_v2
export AUTOLOOP_GIT_SHA=$(git rev-parse --short HEAD)
export AUTOLOOP_SEED=42

# 2. 按触发旁路录制
autoloop.recorder --conf=autoloop/robot/config/data_agent/recorder.pb.txt

# 3. 测试会话全量录制
autoloop.recorder --conf=autoloop/robot/config/data_agent/recorder.pb.txt --full-dump

# 4. 独立 L4 安全进程（只闩锁，不发 /cmd_vel）
autoloop.recorder safety --conf=autoloop/robot/config/data_agent/recorder.pb.txt

# 5. 校验 L4 安全哈希链完整性
autoloop.recorder verify-chain -i ~/.autoloop/records/safety/chain.bin
```

### 4.2 回放、裁决与证据流水线

回放剖面优先级：`--hil` > `--sensors-only` > `--profile`。

```bash
# 开环回放（离线比对）
autoloop.recorder replay -i ep.mcap -r 1 --profile open_loop

# 中栈 SIL 回放（跳过 /cmd_vel，让控制栈重算）
autoloop.recorder replay -i ep.mcap --profile mid_stack

# 传感器注入全栈回放（跳过 /cmd_vel、/plan、BT、任务与感知）
autoloop.recorder replay -i ep.mcap --profile sensor_in

# HIL 硬件在环回放（必须先物理隔离执行器并导出 HIL_ARMED=1）
HIL_ARMED=1 autoloop.recorder replay -i ep.mcap --hil

# 录制 vs 回放动作裁决（生成 overlay.json，不通过返回非零）
autoloop.recorder verdict -a rec.mcap -b replay.mcap -o ep.overlay.json --match 0.95
autoloop.recorder verdict -a rec.mcap -b replay.mcap --interventional

# 重跑 L2-L6 证据流水线（不通过返回非零）
autoloop.recorder pipeline -i ep.sidecar.pb --match 0.95 --coverage 0.8

# 检查 L5 发布门禁（publish_allowed=false 返回非零，可直接进 CI）
autoloop.recorder gate -d ~/.autoloop/records
```

### 4.3 观测写回、转换、上传与云端校验

```bash
# 写回人工观测（必须绑定至少一个非空 evidence_node_id）
autoloop.recorder observe -o ep.observations.jsonl \
  --id obs_1 -d "拐角处局部规划振荡" -n trg_cost_123 --bt FollowPath

# 边侧 MCAP -> LeRobot v2.1 JSONL（含 episode_id/robot_id/content_sha256）
autoloop.recorder convert -i ep.mcap -o /tmp/lerobot_ds --fps 10

# 边侧按 manifest 原子投递
autoloop.recorder upload -s ~/.autoloop/records/episodes -d /data/inbox

# 云端只读校验（验证四元组、溯源 ID 与 SHA-256，不写磁盘）
autoloop.convert check /data/inbox/ep_xxx

# 云端准入后转换
autoloop.convert convert /data/inbox/ep_xxx /data/lerobot_out
```

---

## 5. 最小验收检查（上线前 5 步）

1. **准入生效**：导出完整四元组启动 `autoloop.recorder`，确认日志输出 `admitted=1`。
2. **触发落盘**：触发一次任务完成/失败或急停，确认 `episodes/` 下生成同 stem 的 `.mcap`、`.sidecar.pb`、`.sidecar.json`、`.manifest.json`、`.overlay.json`。
3. **安全链有效**：执行 `autoloop.recorder verify-chain -i <root>/safety/chain.bin` 返回 0 并输出 64 位 `seal`。
4. **转换与反查**：执行 `autoloop.recorder convert` 后抽查 `episode_000000.jsonl` 含 `episode_id`、`robot_id`、`content_sha256`；执行 `autoloop.convert check` 通过，人为破坏字段或文件后应失败。
5. **负向拦截**：清空 `AUTOLOOP_POLICY_VERSION` 后触发录制，确认新 episode 进入 `diagnostics/` 而非 `episodes/`，且上传与云端接收端均拒收。

---

## 6. 常见故障排查

| 现象 | 常见原因 | 排查与处理 |
|---|---|---|
| Episode 进了 `diagnostics/` | 四元组缺项、为空白或填了 `unknown`/`none` | 查看 `sidecar.json` 的 `missing_fields` 并补齐环境变量 |
| `--hil` 直接非零退出 | 未设 `HIL_ARMED=1` 或 `SafetyLatch` 已置位 | 确认物理隔离后导出 `HIL_ARMED=1`，检查闩锁文件原因并复位 |
| `verdict` 失败但 `vx` 相同 | 角速度 `wz` 超出容差或动作序列长度不一致 | `ParamsClose` 会校验全部逗号分量（`vx,wz`），检查转向差异 |
| `gate` 返回非零 | `replay_ok` 为 `pending_replay` 或归因覆盖率/安全门禁未过 | 查看 `gate/latest.json` 中的 `gate.reason` 字段 |
| `observe` 被拒绝 | 缺少 `description` 或 `evidence_node_id` 为空/纯空白 | 从 `sidecar.json` 的 `graph_nodes` 选取有效节点 ID 绑定 |
| 崩溃后 MCAP 尾部截断 | 进程异常退出未写 Footer | 直接用 `RecoverMcap`（`replay`/`convert` 自动调用）恢复完整已落盘记录 |
| 内存占用持续升高 | 高带宽传感器未设字节上限 | 在 `recorder.pb.txt` 中配置 `buffer_max_bytes` 限制载荷内存 |
