# 模块参考

代码根目录为 `AUTOLOOP_SRC_ROOT`（即 `autoloop/autoloop/`），头文件统一按 `#include "common/..."`、`#include "robot/..."`、`#include "cloud/..."` 引用。

---

## 1. 公共模块（`autoloop/common/`）

| 子目录 | 文件 | 职责 |
|---|---|---|
| `common/base/` | `hash_util.{hpp,cpp}` | 流式 $O(1)$ 内存 SHA-256（`Sha256Hasher`/`Sha256File`）、RFC 2104 `HmacSha256Raw`/`HmacSha256Hex` 与恒定时间比较 |
| | `ed25519_util.{hpp,cpp}` | OpenSSL EVP **Ed25519** 非对称密钥对生成、签名与 fail-closed 验签 |
| | `automsgs_util.hpp` | `automsgs` 原生消息内联工具（`HeaderStampNs`、`YawFromQuaternion`、`ImageEncodingChannels`、`MakePoint`/`MakePose2D`/`MakeTwist`） |
| | `conf_loader.hpp` | `autolink` 原生配置解析器（`GetFilePathWithEnv` + `GetProtoFromFile`） |
| | `rt_thread.{hpp,cpp}` / `spsc_ring.hpp` | 线程 CPU 绑核（`PinCurrentThreadToCore`）、RSS 遥测与无锁单生产单消费环形队列 |
| | `time_util.{hpp,cpp}` / `path_util.{hpp,cpp}` / `json_util.{hpp,cpp}` / `status.hpp` | `DualClock`、路径/原子文件工具、JSON 辅助与轻量 `Status` |
| `common/proto/` | `autoloop_conf.proto` | 端云运行时配置 Schema（`DataAgentOptions`、`CloudConvertOptions`、`CloudPipelineOptions`，含 TLS/mTLS、断点续传、限速、S3 与并发 Worker） |
| | `version_tuple.proto` / `data_agent_health.proto` / `trace_metadata.proto` | `DualClock`、`VersionTuple`、`EpisodeSidecar`、健康心跳与追踪元数据 |

---

## 2. 机器人端模块（`autoloop/robot/`）

### 2.0 L0 端侧算法与驱动模块（100% 原生 `automsgs` 数据格式）

| 子模块 | 核心类 | 采用的 `automsgs` 原生消息 |
|---|---|---|
| `robot/drivers/camera/` | `CameraDriver`、`IPrivacyDetector`、`HeuristicPrivacyDetector`、`CallbackPrivacyDetector` | `sensor_msgs::Image`、`sensor_msgs::RegionOfInterest` |
| `robot/drivers/chassis/` | `ChassisDriver`（急停硬归零、加减速限幅、差速运动学） | `geometry_msgs::Twist` |
| `robot/drivers/imu/` | `ImuDriver`（零偏补偿、饱和/`NaN` 拦截、看门狗） | `sensor_msgs::Imu` |
| `robot/drivers/lidar/` | `LidarDriver`（量程/强度滤波、2D 投影、看门狗） | `sensor_msgs::LaserScan`、`geometry_msgs::Point` |
| `robot/localization/` | `OdometryFusion`、`MapMatcher`、`FusionLocalizer`（创新门控） | `nav_msgs::Odometry`、`map_msgs::OccupancyGrid`、`geometry_msgs::Point` |
| `robot/navigation/costmap/` | `Costmap`（指数膨胀层与 `automsgs` 双向转换） | `nav_msgs::Costmap` |
| `robot/navigation/planner/` | `AstarPlanner`、`Planner`、`BehaviorTree` | `geometry_msgs::Point`、`nav_msgs::Path`、`nav_msgs::BehaviorTreeLog` |
| `robot/navigation/controller/` | `PurePursuitController`、`MpcController`、`Controller` | `geometry_msgs::Pose2D`、`nav_msgs::Path`、`geometry_msgs::Twist` |
| `robot/perception/` | `ObstacleDetector`、`Tracker`、`SemanticSegmenter` | `geometry_msgs::Point`、`vision_msgs::Detection2DArray` |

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
| | `upload.{hpp,cpp}` | `UploadEpisodesWithPolicy` | P0–P3 策略门禁（Wi-Fi/充电/预算/限速）+ HTTP(S)/mTLS `PUT` 与 `HEAD`/`PATCH` 断点续传 |
| | `sidecar.{hpp,cpp}` | `WriteSidecarJson`、`WriteManifest`、`WriteReplayOverlay`、`WriteHazardPointer` | 侧车、清单、回放叠加层与 P0 危急指针写出 |
| | `recorder_main.cpp` | `main()` | `autoloop.recorder` 统一 CLI 入口 |

### 2.2 机上代理 `robot/data_agent/`

| 子模块 | 职责 |
|---|---|
| `data_agent_component.{hpp,cpp}` | 旁路主组件：支持 `DataAgentOptions` 配置、异步落盘与 CPU 绑核、内联评估动态 `TriggerCampaignManager` |
| `ring_buffer/` | 线程安全时间窗 + 字节预算环形缓冲 |
| `trigger_manager/` | 规则扇入、手动快照触发与 `TriggerCampaignManager`（HTTP(S)/mTLS 拉取 `/campaigns/latest`） |
| `snapshot_writer/` | 导出 `snapshot.mcap` + SHA-256 + `sidecar.pb`（未准入路由至 `diagnostics/`） |
| `uploader/` | P0–P3 优先级队列与 HTTP PUT / 断点续传投递 |
| `safety_guard/` | `std::atomic<bool>` 线程安全只闩锁守卫与 `/dev/watchdog` 硬件看门狗 |
| `version_stamp/` | 环境变量版本四元组准入（与 `recorder` 规则对齐） |
| `structured_log/` | 结构化事件日志、崩溃处理与 trace 上下文 |
| `telemetry/` | 环形缓冲占用、快照数与上传队列积压指标发布 |

### 2.3 模型同步与部署 `robot/model_sync/`、`conf/`、`launch/`、`deploy/`

- **`robot/model_sync/`**：`ModelSync`、`Ed25519KeyRing`（多 `key_id` 无停机轮换 + 即时吊销列表）、`FetchModel`（支持 HTTP(S)/mTLS Range 断点续传）、`LocalRegistry`（防路径穿越、原子切 `current`、记录 `previous` 与 `Rollback()`）。
- **`conf/` 与 `launch/`**：`autolink` 原生配置与启动文件（`autoloop.launch`、`cloud_pipeline.launch`、`cloud_convert.launch`、`recorder{,_full}.launch`、`safety.launch`、`replay.launch`）。
- **`deploy/`**：生产运维模板（`prometheus_alerts.yml`、端云 `systemd/*.service`、K8s L4 GPU 训练 `train-lerobot-job.yaml`）。

---

## 3. 云端模块（`autoloop/cloud/`）

| 子域 | 目录 | 职责与核心实现 |
|---|---|---|
| **云端常驻服务** | `cloud/pipeline_service.{hpp,cpp}` | `CloudPipelineService`：多线程 HTTP/HTTPS/mTLS 服务、并发 L2 转换 Worker 池、S3/POSIX 归档、内置 `/review` Web 人工复核台与 `/metrics` |
| **入库** | `cloud/ingestion/record_receiver/` | `RecordReceiver::Validate`（双格式只读校验）、`PrivacyGate`（脱敏摘要强门禁）、`IObjectStore`（`LocalPosixObjectStore` 与原生 AWS SigV4 `S3CompatibleObjectStore`） |
| | `cloud/ingestion/record_parser/` | `RecordParser`（支持标准 Foxglove Zstd MCAP 与 `SnapshotWriter` 两种格式）、`GroupByChannel` |
| | `cloud/ingestion/dedup/` | `Dedup`（SHA-256/`episode_id` 持久化原子去重索引）、`SceneClusterer`（分层配额，P0 豁免） |
| **转换** | `cloud/conversion/cli/` | `autoloop.convert` CLI：`serve`（云端闭环常驻服务）、`ingest`、`check`、`convert` |
| | `cloud/conversion/mcap_to_lerobot/` | `ClockAlignment`（严格零阶保持因果对齐 `AlignCausal`）、`FieldMapping`、`ParquetWriter`（零依赖 C++20 原生二进制 Apache Parquet v1 + JSONL）、`VideoEncoder`（FFmpeg H.264/MP4 编码）、`Converter::ConvertEpisode` |
| **治理** | `cloud/governance/` | `MetadataStore`（PostgreSQL `libpq` / SQLite3 WAL / JSONL）、`AutoLabeler`、`HardExampleMiner`（主动学习排序与 P0 晋升）、`ReviewQueue`（持久化状态机，直连 `/review` Web 工作台） |
| **数据集** | `cloud/datasets/` | `DatasetBuilder`（多 episode 聚合物化 `.parquet`/`.mp4` 与分布均衡校验）、`RegressionSet`（固定种子锁定与回归率门禁） |
| **训练/仿真** | `cloud/training/`、`cloud/simulation/` | `train_lerobot.py`（直读二进制 `.parquet` + PyTorch/NumPy MLP + 实验追踪）、`train_perception.py`（障碍风险分类）、`eval_policy.py`（闭环 2D 评估）；`KinematicSimulator`（`automsgs` 原生，含碰撞与执行器延迟） |
| **发布** | `cloud/publishing/` | `ModelRegistry`、`ModelPublisher`（门禁 + KMS/HSM `IArtifactSigner` / `LocalEd25519Signer`）、`HttpModelServer`（线程池/mTLS/Range 206/`HEAD`+`PATCH` 断点续传/`/campaigns/latest`/`/metrics`）、`CanaryRolloutController`（SHA-256 确定性单调分桶与熔断回滚） |
| **诊断/可观测** | `cloud/diagnostics/`、`cloud/observability/` | `ReplayTool`、`RegressionRunner`、`TraceIndex`（持久化多键血缘）、`MonitorBridge`（`automsgs` `DiagnosticStatus`/`DiagnosticArray`）、`LogIngestion`、`TelemetryGate` |

---

## 4. 关键 Protobuf 与产物 Schema

- **证据链 Proto**：[`autoloop/robot/recorder/proto/evidence.proto`](../autoloop/robot/recorder/proto/evidence.proto)
  - 核心消息：`DualClock`、`VersionTuple`、`EpisodeHeader`、`TriggerEvent`、`EventGraph`、`RootCauseCard`、`Observation`、`SafetyEvent`、`ActionEvent`、`ReplayReport`、`BtFailure`、`PublishGate`、`EpisodeSidecar`。
- **录制配置 Proto**：[`autoloop/robot/recorder/proto/recorder_options.proto`](../autoloop/robot/recorder/proto/recorder_options.proto)
  - 关键字段：`output_dir`、`buffer_sec`、`buffer_max_bytes`、`channels`、`path_deviate_m`、`cost_spike_sigma`、`localization_quality_floor`、`require_version_tuple`、`p2_sample_rate`、`p3_sample_rate`、`max_cmd_vx`、`max_cmd_wz`、`full_dump`、`flush_period_sec`。
- **LeRobot JSONL 溯源字段**：每行均包含 `episode_id`、`robot_id`、`content_sha256`、`timestamp`、`frame_index`、`episode_index`、`index`、`task_index`、`next.done`、`observation.state`、`action`。
