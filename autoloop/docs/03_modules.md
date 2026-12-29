# 模块参考

代码根目录为 `AUTOLOOP_SRC_ROOT`（即 `autoloop/autoloop/`），头文件统一按 `#include "common/..."`、`#include "robot/..."`、`#include "cloud/..."` 引用。

---

## 1. 公共模块（`autoloop/common/`）

| 子目录 | 文件 | 职责 |
|---|---|---|
| `common/base/` | `hash_util.{hpp,cpp}` | SHA-256 十六进制摘要与文件哈希（`Sha256Hex`、`Sha256File`） |
| | `time_util.{hpp,cpp}` | `DualClock` 与 `SleepNs`（优先转发 `autolink::Time`，无 autolink 时回退 `std::chrono`） |
| | `path_util.{hpp,cpp}` | 路径拼接、目录创建、文件读写/复制与环境变量读取 |
| | `json_util.{hpp,cpp}` | JSON 读写辅助 |
| | `status.hpp` | 轻量 `Status` 返回类型 |
| `common/proto/` | `version_tuple.proto` | 通用 `DualClock`、`VersionTuple`、`EpisodeSidecar` 定义 |
| | `data_agent_health.proto` | 机上代理健康与遥测心跳定义 |
| | `trace_metadata.proto` | 端云追踪元数据定义 |

---

## 2. 机器人端模块（`autoloop/robot/`）

### 2.1 证据链主进程 `robot/recorder/`（L0–L6）

| 层级 | 文件 | 关键类 / 函数 | 说明 |
|---|---|---|---|
| **L0** | `clock.{hpp,cpp}` | `NowDualClock`、`DualClockFromMono` | 双时钟生成与历史样本 UTC 偏移校正 |
| | `version_tuple.{hpp,cpp}` | `MakeVersionTuple`、`IsAdmitted` | 四元组组装（环境变量优先于配置）与空白/占位符过滤 |
| | `episode.{hpp,cpp}` | `EpisodeTracker`、`EpisodeState` | BT 根状态机、目标触发、会话模式与关闭时间/原因记录 |
| | `value_tier.{hpp,cpp}` | `DecideUpload` | P0–P3 上传决策与基于 `episode_id|scene` 的确定性抽样 |
| **L1** | `subscriber.{hpp,cpp}` | `BypassSubscriber` | `RawMessage` 旁路订阅、启发式 QoS、`std::atomic<bool>` 单次 schema 发送 |
| | `rolling_buffer.{hpp,cpp}` | `RollingBuffer`、`Sample`、`SampleFlag` | 互斥保护时间窗 + 可选 `max_bytes` 字节上限，`TakeAll()` 零拷贝移出 |
| | `trigger.{hpp,cpp}` | `TriggerEngine` | 急停、BT 恢复/失败、路径偏离、Cost 尖峰、超时、接管、定位质量与最高优先级分类 |
| | `signals.{hpp,cpp}` | `ParseOdom`/`ParsePath`/`ParseTwist`/`ParseCost`/`ParseTaskResult`/`PathTracker`/`TwistToAction` | 按 `SampleFlag` 按需解析 `automsgs`，不改写控制 |
| | `mcap_writer.{hpp,cpp}` | `McapWriter`、`RecoverMcap`、`ReadMcapMetadata` | 直接流写 MCAP、`Flush()`、崩溃安全恢复（防长度越界）与元数据读取 |
| | `recorder.{hpp,cpp}` | `Recorder`、`LoadRecorderOptions`、`DefaultRecordRoot` | 编排 L0–L6 在线录制、周期刷盘与封口落盘 |
| **L2** | `event_graph.{hpp,cpp}` | `BuildEventGraph` | 按时间排序的事件图与有向 `temporal`/`context` 边 |
| | `root_cause.{hpp,cpp}` | `RankRootCauses`、`RerollHypothesis` | BFS 最短跳数根因卡片排序与历史失败/成功集重跑验证 |
| | `observation.{hpp,cpp}` | `AcceptObservation`、`AppendObservationJsonl` | 强绑定 `evidence_node_id` 的观测准入与 JSONL 追加 |
| **L3** | `bt_attribution.{hpp,cpp}` | `AttributeBtFailure` | 500ms 传播窗穿透容器节点定位根因叶子节点 |
| **L4** | `hash_chain.{hpp,cpp}` | `SafetyHashChain`、`Sha256` | 长度前缀规范化 SHA-256 哈希链、校验与原子持久化 |
| | `safety_monitor.{hpp,cpp}` | `SafetyMonitor`、`EvaluateCommand` | 独立 L4 进程；`NaN/Inf` 与平面合速度/角速度拦截；只闩锁不发 `/cmd_vel` |
| | `safety_latch.{hpp,cpp}` | `SafetyLatch` | 基于原子 `rename` 的跨进程安全闩锁文件 |
| **L5** | `metrics.{hpp,cpp}` | `MetricFromSidecar`、`ComputeMetrics`、`EvaluateGate`、`WriteGateSnapshot` | MPS/MPD、P95/P99、最差 5% 成功率、归因覆盖率与门禁判定 |
| **L6** | `replay.{hpp,cpp}` | `ActionMatch`、`FactualReplay`、`InterventionalReplay`、`PendingReplay` | 多分量逗号参数容差比对与三类回放报告 |
| | `player.{hpp,cpp}` | `PlayMcap`、`CompareMcaps`、`ParseReplayProfile`、`SkipReplayTopic` | SIL/HIL 回放发布器与逐元素 `bit_exact` 裁决 |
| | `pipeline.{hpp,cpp}` | `RunEvidencePipeline` | 单 episode 离线重跑完整 L2–L6 流水线 |
| **边侧工具** | `convert.{hpp,cpp}` | `ConvertMcapToLeRobot` | MCAP 转 LeRobot v2.1 JSONL（含排序对齐与溯源字段） |
| | `upload.{hpp,cpp}` | `UploadEpisodes` | 按 manifest 原子投递（`.manifest.json` 最后提交） |
| | `sidecar.{hpp,cpp}` | `WriteSidecarJson`、`WriteManifest`、`WriteReplayOverlay`、`WriteHazardPointer` | 侧车、清单、回放叠加层与 P0 危急指针写出 |
| | `recorder_main.cpp` | `main()` | `autoloop.recorder` 统一 CLI 入口 |

### 2.2 机上代理 `robot/data_agent/`

| 子模块 | 职责 |
|---|---|
| `data_agent_component.{hpp,cpp}` | 旁路主组件：零多余拷贝触发检测、未准入数据禁止入上传队列、遥测上报 |
| `ring_buffer/` | 线程安全时间窗 + 字节预算环形缓冲 |
| `trigger_manager/` | 规则扇入与手动快照触发 |
| `snapshot_writer/` | 导出 `snapshot.mcap` + SHA-256 + `sidecar.pb`（未准入路由至 `diagnostics/`） |
| `uploader/` | P0–P3 优先级队列与基于 offset + 原子重命名的 `ResumeCopy` 断点续传 |
| `safety_guard/` | `std::atomic<bool>` 线程安全只闩锁守卫 |
| `version_stamp/` | 环境变量版本四元组准入（与 `recorder` 规则对齐） |
| `structured_log/` | 结构化事件日志、崩溃处理与 trace 上下文 |
| `telemetry/` | 环形缓冲占用、快照数与上传队列积压指标发布 |

### 2.3 模型同步与部署 `robot/model_sync/`、`bringup/`、`config/`、`scripts/`

- **`robot/model_sync/`**：`ModelSync`、`FetchModel`（`.tmp` 原子拷贝）、`LocalRegistry`（防路径穿越、原子切 `current`、记录 `previous` 与 `Rollback()`）。
- **`robot/bringup/`**：
  - Launch：`recorder.launch`（旁路采集）、`recorder_full.launch`（全量测试）、`recorder_safety.launch`（独立安全层）、`system.launch`（全栈）、`dev.launch`、`minimal.launch`。
  - DAG：`data_agent.dag`、`model_sync.dag`、`drivers.dag`、`localization.dag`、`perception.dag`、`navigation.dag`、`monitor.dag`。
- **`robot/config/`**：
  - `data_agent/recorder.pb.txt`：录制器默认配置。
  - `data_agent/{conservative,aggressive,minimal}.yaml`：三档采样/内存预设。
  - `model_sync/sync_policy.yaml`、`robot/{robot_params,safety_params}.yaml`、`autolink/{scheduler,transport}.yaml`。
- **`robot/scripts/`**：`build.sh`、`install_deps.sh`、`run_data_agent.sh`、`sync_model.sh`、`trigger_snapshot.sh`、`self_check.sh`、`log_rotate.sh`。

---

## 3. 云端模块（`autoloop/cloud/`）

| 子域 | 目录 | 职责与核心实现 |
|---|---|---|
| **入库** | `cloud/ingestion/record_receiver/` | `RecordReceiver::Validate`（只读校验）、`Ingest`、`HashVerifier`（禁空哈希、大小写不敏感）、`ArchiveStore`（防路径穿越、原子归档） |
| | `cloud/ingestion/record_parser/` | `RecordParser`（时间稳定排序）、`mcap_chunk_reader`（魔数与防溢出校验）、`GroupByChannel` |
| | `cloud/ingestion/dedup/` | `Dedup`（SHA-256/`episode_id` 持久化原子去重索引）、`SceneClusterer`（按环境/场景/优先级分层配额，P0 豁免配额） |
| **转换** | `cloud/conversion/cli/` | `autoloop.convert` CLI：`check`（只读校验）与 `convert`（端到端转换） |
| | `cloud/conversion/mcap_to_lerobot/` | `ClockAlignment`（单调校验+最近邻对齐）、`FieldMapping`、`ParquetWriter`（原子写 LeRobot v2.1 与溯源字段）、`VideoEncoder`（确定性帧索引）、`Converter::ConvertEpisode` |
| **治理** | `cloud/governance/` | `MetadataStore`（原子 JSONL 索引）、`AutoLabeler`（准入+优先级自动分流）、`SuccessPool`（分层配额）、`FailurePool`（优先级 TopK）、`ReviewQueue`（Pending/Claimed/Approved/Rejected 持久化状态机） |
| **数据集** | `cloud/datasets/` | `DatasetBuilder`（多 episode 聚合与确定性 `dataset_sha256` 血缘清单）、`RegressionSet`（固定种子锁定与回归率门禁） |
| **训练/仿真** | `cloud/training/`、`cloud/simulation/` | `train_lerobot.py`/`train_perception.py`/`eval_policy.py`（溯源校验+确定性种子+原子产出）；`ScenarioLoader`、`ReplayController` 批量回放 |
| **发布** | `cloud/publishing/` | `ModelRegistry`（版本注册/晋升/废弃原子持久化）、`ModelPublisher`（强制安全/回归/回放门禁 + SHA-256 校验后原子发布） |
| **诊断/可观测** | `cloud/diagnostics/`、`cloud/observability/` | `ReplayTool`（多维轨迹容差比对）、`RegressionRunner`、`TraceIndex`（多键追踪）、`MonitorBridge`（有界告警桥接）、`LogIngestion`、`TelemetryGate`（机队健康门禁） |

---

## 4. 关键 Protobuf 与产物 Schema

- **证据链 Proto**：[`autoloop/robot/recorder/proto/evidence.proto`](../autoloop/robot/recorder/proto/evidence.proto)
  - 核心消息：`DualClock`、`VersionTuple`、`EpisodeHeader`、`TriggerEvent`、`EventGraph`、`RootCauseCard`、`Observation`、`SafetyEvent`、`ActionEvent`、`ReplayReport`、`BtFailure`、`PublishGate`、`EpisodeSidecar`。
- **录制配置 Proto**：[`autoloop/robot/recorder/proto/recorder_options.proto`](../autoloop/robot/recorder/proto/recorder_options.proto)
  - 关键字段：`output_dir`、`buffer_sec`、`buffer_max_bytes`、`channels`、`path_deviate_m`、`cost_spike_sigma`、`localization_quality_floor`、`require_version_tuple`、`p2_sample_rate`、`p3_sample_rate`、`max_cmd_vx`、`max_cmd_wz`、`full_dump`、`flush_period_sec`。
- **LeRobot JSONL 溯源字段**：每行均包含 `episode_id`、`robot_id`、`content_sha256`、`timestamp`、`frame_index`、`episode_index`、`index`、`task_index`、`next.done`、`observation.state`、`action`。
