# 第一性原理视角的 Autoloop 正确性、稳定性与安全性证明

脱离任何行业热词，回到物理定律、信息论与反馈控制理论的**第一性原理**，机器人数据闭环系统只有同时满足以下 **五条公理**，在量产环境下才是数学上正确且物理上安全的。

---

## 公理 1：物理非侵入与有界资源（Zero Interference & Bounded Resources）

- **第一性原理**：机器人是受限于有限 RAM、有限闪存寿命（eMMC/SSD）与硬实时控制周期的物理系统。旁路观测系统绝不能通过反压、锁竞争或 `ENOSPC`（磁盘写满）反噬主控制栈。
- **`autoloop` 的机械化保障**：
  1. **通信层**：`BypassSubscriber` 强制 `RawMessage` + `BEST_EFFORT` + `KEEP_LAST`，永不阻塞发布者。
  2. **内存层**：`RollingBuffer` / `RingBuffer` 同时受时间窗（`buffer_sec`）和载荷字节上限（`buffer_max_bytes`）双重约束，超限 FIFO 驱逐并计数。
  3. **存储层（`disk_guard.{hpp,cpp}`）**：落盘前校验剩余磁盘空间；低于 `min_free_bytes`（默认 256MB）先按 **P3 → P2 → P1** 顺序淘汰最旧 episode（**永不自动淘汰 P0 安全证据**）；若仍不足直接触发磁盘熔断停止写入，为操作系统、定位建图与 `SafetyLatch` 保留安全余量。

---

## 公理 2：失效安全，绝不失效放行（Fail-Safe, Never Fail-Open）

- **第一性原理**：在物理世界，当安全状态不可观测、文件损坏或模型校验失败时，唯一安全假设是"不安全"（Fail-Closed）。
- **`autoloop` 的机械化保障**：
  1. **安全闩锁（`safety_latch.cpp`）**：写入采用 `.tmp` + 原子 `rename`；读取时若文件不存在返回未闩锁，**若文件存在但不可读、截断或首字节非 `'0'`，一律 Fail-Closed 返回 `true`（已闩锁）**。
  2. **独立安全监控（`safety_monitor.{hpp,cpp}`）**：拦截线/角速度越界、平面合速度 $\sqrt{v_x^2 + v_y^2} > v_{\max}$、`NaN/Inf` 数值发散以及加速度跳变 $|\Delta v / \Delta t| > a_{\max}$；触发 `kFallback` 时仅置位闩锁并立即原子落盘 SHA-256 哈希链，绝不发布 `/cmd_vel`。
  3. **HIL 硬门禁（`recorder_main.cpp`）**：`--hil` 同时强制要求 `HIL_ARMED=1` 与 `SafetyLatch == false`。
  4. **OTA 验签回灌（`model_sync.cpp`）**：`SyncVerified` 先拷贝到缓存并校验 `Sha256File(dst) == expected_sha256`，不匹配则立即删除脏文件并保持旧版 `current` 不动，绝不把损坏权重切上线。

---

## 公理 3：严格因果律（No Look-Ahead Leakage）

- **第一性原理**：策略学习本质是拟合条件分布 $P(a_t \mid o_{\le t})$。若在离线数据对齐阶段使用 $t_{\text{obs}} > t_{\text{act}}$ 的未来传感器帧去配对动作 $a_t$，模型会学到"偷看未来"的虚假相关（Causal Confusion），离线指标极佳而真机必发振荡。
- **`autoloop` 的机械化保障**：
  1. **双时钟偏移校正（`clock.cpp`）**：`DualClockFromMono` 根据 `now_mono - monotonic_ns` 反推真实历史 UTC 时间戳。
  2. **严格因果对齐（`clock_alignment.cpp`）**：`AlignCausal` 强制要求 `aux_t <= ref_t` 且 `ref_t - aux_t <= max_staleness_ns`（零阶保持），并作为 `Converter::ConvertEpisode` 的默认对齐模式（`causal_only = true`）。
  3. **因果图方向（`event_graph.cpp`）**：仅当触发器早于 BT 状态变化（`t_trg < t_bt`）才建立 `trigger -> bt` 前驱边，防止事后症状反向污染根因排序。

---

## 公理 4：端到端加密血缘与不可篡改（End-to-End Provenance）

- **第一性原理**：任何线上模型退化或安全事故，必须在 $O(1)$ 路径内可确定性追溯到「模型 SHA → 数据集 SHA → Episode SHA → 原始 MCAP + 版本四元组」。
- **`autoloop` 的机械化保障**：
  1. **四元组准入**：`policy_version` / `env_version` / `git_sha` / `seed` 任一缺失、空白或占位符，即 `admitted=false` 进入 `diagnostics/`。
  2. **传输防损坏**：`Recorder::FlushLocked` 封口后计算 `.mcap` SHA-256 写入 `manifest.json`；`upload.cpp` 上传前二次核验；云端 `RecordReceiver::Validate` 入库前再次校验（拒绝空哈希）。
  3. **行级可反查**：LeRobot v2.1 每一行均携带 `episode_id`、`robot_id`、`content_sha256`；多 episode 数据集生成确定性 `dataset_sha256` 写入 `lineage.json`。
  4. **L4 哈希链**：长度前缀规范化覆盖完整时间与四元组字段，原子持久化防掉电损坏。

---

## 公理 5：外层反馈控制稳定性（Anti-Distribution-Collapse & Circuit Breaker）

- **第一性原理**：数据闭环是一个外层慢速反馈回路。若将未过滤的失败轨迹当成专家示范、或让单一来源/单一场景垄断训练集、或一步全量推新模型，闭环必然发散（分布坍塌 / 灾难性遗忘 / 机队级故障）。
- **`autoloop` 的机械化保障**：
  1. **隔离专家与反例**：`AutoLabeler` 明确标记 P0 失败与 P1 接管 `trainable=false`（需人工审核/修正），防止把错误控制轨迹直接喂给模仿学习。
  2. **防分布坍塌（`DatasetBalancePolicy`）**：`DatasetBuilder` 支持限制单台机器人占比（`max_single_robot_share`）与单任务占比（`max_single_task_share`），并在 `lineage.json` 记录多样性统计。
  3. **防回归棘轮（Ratchet）**：`HardExampleMiner::PromoteToRegression` 把人审确认的 P0 失败自动沉淀为固定种子 `RegressionSet` 永久防回归场景，确保系统能力单调递增。
  4. **阶梯放量与熔断（`CanaryRolloutController`）**：`Shadow(0%) → Canary(5%) → 25% → 50% → 100%`，安全事件（MPD）零容忍自动熔断并联动 `ModelSync::Rollback()`。

---

## 公理 6：高性能 C++ 零拷贝 / 流式有界 I/O 与密码学真实性（2026 量产加固）

- **流式 $O(1)$ 内存哈希（`common/base/hash_util.{hpp,cpp}`）**：`Sha256Hasher` 与 `Sha256File` 以固定 64 KB 分块增量计算摘要，消除大体积 MCAP / 权重文件整文件读入内存的 OOM 风险；提供 RFC 2104 `HmacSha256Hex` 与恒定时间比较 `ConstantTimeEquals`。
- **无锁热路径与异步落盘（`common/base/spsc_ring_buffer.hpp`、`data_agent_component.{hpp,cpp}`）**：`SpscRingBuffer<T, N>` 采用 64 字节缓存行对齐与 acquire/release 原子序，零堆分配且永不阻塞 L0 传感器线程；`DataAgentComponent::StartAsync()` 将磁盘写入解耦至后台工作线程并具备有界背压计数；`RingBuffer` 具备时钟回拨保护。
- **流式 HTTP/1.1 传输与断点续传（`http_model_server.{hpp,cpp}`、`resumable_upload.cpp`）**：模型下发支持 64 KB 流式发送与 `Range: bytes=N-`（`206 Partial Content`），并支持 `PUT /episodes/<id>/<file>` + `X-Content-SHA256` 实时流式校验入库与 Socket 超时保护。
- **端到端密码学签名与视觉脱敏证明**：`ModelPublisher` 支持 **OpenSSL Ed25519 非对称 PKI 签名**（云端独占私钥，`ModelSync::SyncEd25519` 端侧仅存 32 字节公钥 Fail-Closed 验签，单机失陷无法伪造车队签名），同时兼容 HMAC-SHA256；`CameraDriver::DesensitizeRois` 对像素级 ROI 执行打码并生成脱敏前/后 SHA-256 证明，由云端 `PrivacyGate` 恒定时间核验。
- **原生 FFmpeg MP4 编码、实时核心隔离、硬件看门狗与云存储抽象**：`VideoEncoder::EncodeRgbToMp4` 基于 `libavcodec`/`libavformat`/`libswscale` 将相机帧原子编码为标准 MP4（H.264/MPEG-4）；`rt_thread.{hpp,cpp}` 提供 Linux CPU 亲和性绑定、调度策略与 `/proc/self/statm` RSS 遥测；`HardwareWatchdog` 支持 `/dev/watchdog` ioctl 与超时 Fail-Closed 闩锁；`IObjectStore` / `LocalPosixObjectStore` 解耦云端对象存储后端。
- **交付产物收敛**：对外仅导出 `libautoloop_robot.so`（端侧）与 `libautoloop_cloud.so`（云端）两个合并动态库，以及 `autoloop.recorder`、`autoloop.convert` 两个生产 CLI；内部子模块静链接归档隔离至 `_internal_lib/`，43 套 CTest（133 个 GTest 用例）隔离至 `tests/`。

---

## 行业对标与实事求是的演进边界

对照自动驾驶与具身智能行业（Waymo / Tesla FSD / Apollo / LeRobot / Foxglove）量产闭环标准：

- **已达单机/车队核心引擎完备级（软件架构与算法闭环 100% 闭环）**：
  - L0 传感器/定位/规划/控制/感知全栈确定性 C++20 模块（零空桩）；
  - L1 旁路异步采集、无锁 SPSC、Linux CPU 核心隔离与硬件看门狗、动态 Trigger Campaign、影子模式、DiskGuard、Fail-Closed SafetyLatch、MCAP Zstd 压缩与流式 HTTP/策略门禁上传；
  - L2 隐私像素脱敏与签名核验、去重、对象存储抽象、Protobuf 数值张量解码与 FFmpeg MP4 视频编码转 LeRobot v2.1；
  - L3 SQLite3 WAL 元数据、自动标注、难例挖掘自动晋升回归集、均衡构建器；
  - L4/L5 离线训练（PyTorch / stdlib SGD）、2D 运动学闭环仿真与真实策略 Rollout 评估、**Ed25519 非对称 PKI 签名发布**与流式 Range OTA、Canary 自动熔断回滚；
  - L6 Trace 索引、根因归因、监控桥接与全量自动化测试。
- **走向千台级云原生集群与功能安全真机认证的外部基础设施边界（按需对接）**：
  1. **mTLS / KMS 托管**：已具备 OpenSSL Ed25519 非对称验签；公网车队部署时需在反向代理/网关层启用 mTLS，并将 Ed25519 私钥托管于云端 KMS/HSM（端侧公钥固化于只读分区或 TPM）。
  2. **Apache Arrow 原生二进制 Parquet**：已具备原生 FFmpeg MP4 编码与 LeRobot v2.1 JSONL 帧格式；PB 级 GPU 集群直读可按需将 `ParquetWriter` 后端切换为 Apache Arrow C++ Parquet 写入器。
  3. **高保真 3D 物理与渲染仿真器**：当前 L5 具备确定性 2D 运动学与执行器延迟闭环仿真；多模态视觉/VLA/灵巧操作任务需对接 Isaac Sim / MuJoCo / Gazebo 渲染与接触动力学引擎。
  4. **分布式云端存储与自动检测脱敏**：已通过 `IObjectStore` 解耦存储接口；千台车队可对接 S3/OSS 实现类、PostgreSQL（`libpq`）与 K8s/Ray 分布式训练调度，并将 `CameraDriver::DesensitizeRois` 接入真机人脸/车牌检测模型自动输出 ROI。
  5. **功能安全硬件协同（ISO 13849 / ISO 26262）**：软件层 `SafetyMonitor` / `SafetyLatch` / `HardwareWatchdog`（`/dev/watchdog`）需与独立 MCU 安全继电器及 Linux `PREEMPT_RT` 内核协同认证部署。
