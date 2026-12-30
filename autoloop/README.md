# Autoloop

> English quickstart: [Standalone Components Guide](../docs/STANDALONE_COMPONENTS.md#3-autoloop--edge-to-cloud-robot-data-closed-loop)

机器人端云数据闭环基础设施（C++20 / `autolink` 原生），贯通 **端侧旁路采集 → 云端清洗转换 → 治理构集 → 离线训练 → 闭环评估与签名 OTA** 完整迭代链路。

面向自主导航与策略学习机器人的**长尾故障归因、确定性回放验证、LeRobot 数据资产沉淀、策略防回归迭代与机队安全发版**；端侧以独立进程旁路运行，控制零侵入、安全失效安全（Fail-Closed）。

---

## 闭环拓扑与 L0–L6 分层

```text
[Edge / libautoloop_robot.so]
  L0 Robot Stack (automsgs 原生) ──(BEST_EFFORT 旁路)──► L1 autoloop.recorder / DataAgent (SPSC / 有界滚动窗 / TriggerCampaign / Zstd MCAP)
  Safety Plane   ──(独立进程隔离)──────────────────────► autoloop.recorder safety (Fail-Closed SafetyLatch / SHA-256 Chain / Watchdog)
        │ mTLS + HEAD/PATCH 断点续传 + 带宽限速 + SHA-256       ▲ Ed25519KeyRing 轮换/吊销 + mTLS Range OTA + 原子回滚
        ▼                                                      │
[Cloud / libautoloop_cloud.so]
  L2 HttpModelServer(线程池/mTLS) ─► RecordReceiver ─► PrivacyGate ─► Dedup ─► 并发 L2 Worker(因果对齐 → 二进制 Parquet + MP4) ─► S3/POSIX
  L3 MetadataStore(PostgreSQL/SQLite WAL) ─► AutoLabel / HardExampleMiner ─► /review Web 复核台 ─► DatasetBuilder + RegressionSet
  L4 离线训练(直读 Parquet / PyTorch·NumPy / 固定种子) ─► L5 KinematicSimulator 闭环门禁 ─► ModelPublisher(KMS/Ed25519) ─► CanaryRollout(确定性分桶)
  L6 TraceIndex / RootCause / ReplayTools / MonitorBridge(DiagnosticArray) / Prometheus(/metrics)
```

| 层级 | 职责边界 | 核心机制 | 落地场景 |
| :--- | :--- | :--- | :--- |
| **L0 执行层** | 物理交互与原始观测生产 | 全量 `automsgs` 原生消息、传感驱动、融合定位、感知跟踪、规划控制（Costmap / A* / BT / MPC）、可插拔隐私检测与像素脱敏（`IPrivacyDetector`） | 机器人在线导航与任务执行，向旁路提供脱敏观测、状态、控制量与行为树事件 |
| **L1 采集层** | 非侵入证据捕获与回传 | 旁路订阅、无锁 SPSC 有界缓冲、P0–P3 触发与云端动态 Campaign 拉取、影子分歧、磁盘熔断、Zstd MCAP、mTLS + `HEAD`/`PATCH` 断点续传与带宽限速 | 捕获故障、接管、定位退化等长尾片段，在弱网/蜂窝下受控断点续传 |
| **L2 入库转换层** | 合规校验与多模态转换 | 并发 L2 Worker 池、SHA-256 核验、隐私脱敏摘要门禁、场景去重、零阶保持因果对齐、原生二进制 Apache Parquet v1 + FFmpeg H.264 MP4 与 S3 SigV4 对象归档 | 清洗多机原始录包、剔除冗余与未脱敏帧，直接产出可训练的二进制 LeRobot v2.1 资产 |
| **L3 数据治理层** | 资产编目、人审与均衡构集 | PostgreSQL `libpq` / SQLite WAL 元数据存储、自动分级（反例默认 `trainable=false`）、内置 `/review` Web 人工复核台、主动学习排序、一键晋升锁定回归集 | 隔离错误示范、防止单机/单任务分布坍塌，高效人审并将线上 P0 故障固化为回归基线 |
| **L4 模型训练层** | 可复现策略与感知产成 | 固定随机种子、直读二进制 `.parquet`、版本四元组与数据集血缘绑定、PyTorch / NumPy MLP 策略训练与感知风险分类器、逐 Epoch 实验追踪 | 产出可复现、可审计的策略与感知权重检查点 |
| **L5 评估发布层** | 门禁拦截与安全交付 | 2D 闭环运动学仿真（`automsgs` 原生，含碰撞与执行器延迟）、回归门禁、KMS/HSM `IArtifactSigner` + `Ed25519KeyRing` 密钥轮换与吊销、确定性哈希灰度分桶与熔断回滚 | 发版前拦截能力退化，支持无停机密钥轮换与阶梯放量自动回滚 |
| **L6 诊断观测层** | 故障定界与可观测性 | 因果事件图与 BT 根因排序、SIL/HIL 分档回放、动作一致率裁决（`verdict`）、全链路血缘检索、`DiagnosticArray` 告警桥与 Prometheus `/metrics` | 线上异常快速归因、离线确定性复现验证并接入车队监控告警 |
| **安全防线（正交）** | 物理兜底与证据防篡改 | 独立进程 `SafetyMonitor`、原子 `SafetyLatch`、SHA-256 哈希链、`/dev/watchdog`、HIL 双重门禁 | 越速/加速度跳变/`NaN` 即刻闩锁并留存不可篡改事故证据 |

---

## 交付产物（两库两程序）

| 产物 | 路径 | 说明 |
| :--- | :--- | :--- |
| `libautoloop_robot.so` | `build/lib/` | 端侧合并库（`common/proto`、L0 模块、L1 采集/上传、安全监控、L5 `ModelSync`） |
| `libautoloop_cloud.so` | `build/lib/` | 云端合并库（L2 入库/转换/FFmpeg、L3 治理/SQLite/数据集、L5 仿真/发布/HTTP、L6 诊断） |
| `autoloop.recorder` | `build/bin/` | 端侧 CLI（旁路录包、`safety`、`replay`、`upload`、`convert`、`verdict`、`gate`、`verify-chain`） |
| `autoloop.convert` | `build/bin/` | 云端常驻闭环服务（`serve`：HTTP/mTLS、`/review`、`/metrics`、`/models`）与离线转换/校验 CLI |

---

## 对机器人研发与量产的核心收益

### 研发期（缩短迭代周期，让问题可复现、模型不退化）

| 研发痛点 | Autoloop 机制 | 实际收益 |
| :--- | :--- | :--- |
| 现场偶发 Bug 难复现、日志无上下文 | P0–P3 自动触发 + 因果事件图 + BT 根因排序 + SIL/HIL 回放裁决 | 一次触发即可离线确定性复现并定位根因，免去反复赴现场复测 |
| 录包海量冗余，训练数据脏乱、离线好线上差 | 影子分歧筛选、失败/接管自动隔离（`trainable=false`）、严格因果对齐（`AlignCausal`） | 仅留高价值样本、消除未来观测泄漏，显著提升有效数据占比与真机迁移率 |
| 修好新场景却打坏旧能力（迭代回归） | 人审 P0 难例自动晋升锁定种子 `RegressionSet` + 闭环仿真 CI 门禁 | 能力单调递增，发版前自动拦截回归缺陷 |
| 训练结果不可复现、线上异常难追责 | 版本四元组准入 + 全链路血缘反向溯源（`模型签名/SHA → 数据集 → Episode → 原始 MCAP`） | 任意模型权重可 $O(1)$ 追溯至精确训练数据、代码版本与随机种子 |

### 量产期（保障安全稳态，严控机队成本与发版风险）

| 量产风险 | Autoloop 机制 | 实际收益 |
| :--- | :--- | :--- |
| 数据采集拖慢控制环或写满磁盘拖垮整机 | `BEST_EFFORT` 旁路、无锁 SPSC、异步落盘与 CPU 核隔离；$O(1)$ 流式 I/O；`DiskGuard` 按 P3→P2→P1 淘汰并永久保护 P0 | 控制零抖动、内存不 OOM、磁盘不 `ENOSPC`，长期无人值守稳定运行 |
| 策略异常引发物理碰撞或事故无法取证 | 独立进程 `SafetyMonitor` + 原子 `SafetyLatch`（Fail-Closed）+ SHA-256 防篡改哈希链 + `/dev/watchdog` | 越速/加速度跳变/`NaN` 即刻安全停机兜底，并留存不可篡改事故证据 |
| 机队全量回传导致流量与云存储费用失控 | 端侧分级采样 + Zstd MCAP 压缩 + Wi-Fi/充电/流量预算门禁 + 云端场景去重 | 仅回传高价值增量数据，大幅压降蜂窝流量与云端存储成本 |
| OTA 模型被篡改或新版本引发机队级故障 | OpenSSL **Ed25519** 非对称签发（端侧仅存公钥）+ `Shadow → 5% → 25% → 50% → 100%` 灰度与 MPD 熔断原子回滚 | 单机失陷不波及车队，模型缺陷严格收敛在灰度小流量内并自动回退 |
| 视觉数据合规风险 | 端侧 ROI 像素级脱敏 + SHA-256 摘要绑定，云端 `PrivacyGate` 强制核验 | 杜绝未脱敏人脸/车牌画面进入训练与持久化存储 |

---

## 快速上手

### 1. 构建与验证

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build -j$(nproc)
cd build && ctest --output-on-failure -j$(nproc)
python3 ../autoloop/cloud/training/eval/run_e2e_check.py
```

### 2. `autolink` 原生启动与参数加载

```bash
# 从 autonomy 仓库根目录配置（autolink 依据 AUTOLINK_PATH / AUTOLINK_CONF_PATH / AUTOLOOP_CONF_PATH 解析 .pb.conf 与 .pb.txt）
export PATH=$PWD/autoloop/build/bin:$PWD/build/bin:$PATH
export AUTOLINK_PATH=$PWD/autoloop
export AUTOLINK_CONF_PATH=$PWD/autoloop/conf
export AUTOLOOP_CONF_PATH=$PWD/autoloop/conf
export AUTOLINK_LAUNCH_PATH=$PWD/autoloop/launch

# 可选：注入准入版本四元组（缺失任一字段将归入 diagnostics/）
export AUTONOMY_POLICY_VERSION=nav_v2.1 AUTONOMY_ENV_VERSION=office_v1 AUTONOMY_SEED=42 AUTONOMY_GIT_SHA=$(git rev-parse --short HEAD)

# 启动端侧双进程（L1 旁路录包 + 独立进程安全监控）
autolink launch start autoloop.launch
# 优雅停止（发送 SIGINT 刷盘封口）
autolink launch stop autoloop.launch
```

按需单模块启动：

```bash
autolink launch start recorder.launch        # L1 旁路录包 (conf/recorder.pb.txt)
autolink launch start recorder_full.launch   # 全量录包会话 (conf/recorder_full.pb.txt)
autolink launch start safety.launch          # 独立安全监控 (conf/recorder_safety.pb.txt)
AUTOLOOP_REPLAY_MCAP=/path/ep.mcap autolink launch start replay.launch
autolink launch start cloud_pipeline.launch  # 云端 L2–L6 闭环常驻服务（/review 复核台 + /metrics + OTA）
AUTOLOOP_CONVERT_IN=/in/ep AUTOLOOP_CONVERT_OUT=/out/ds autolink launch start cloud_convert.launch
```

### 3. 离线工具链

```bash
autoloop.recorder verify-chain -i /tmp/autoloop/records/safety/chain.bin
autoloop.recorder upload -s /tmp/autoloop/records/episodes -d https://cloud:8088/episodes \
  --chunk-bytes=262144 --max-rate=4194304 --ca=ca.crt --cert=robot.crt --key=robot.key
autoloop.recorder verdict -a recorded.mcap -b replayed.mcap -o overlay.json
autoloop.recorder gate -d /tmp/autoloop/records

autoloop.convert check /data/inbox/ep_001
autoloop.convert convert --conf=cloud_convert.pb.txt /data/inbox/ep_001 /data/lerobot/ep_001

python3 autoloop/cloud/training/policies/train_lerobot.py --dataset /data/lerobot_ds --out /data/ckpt --epochs 50 --seed 42
python3 autoloop/cloud/training/eval/eval_policy.py --checkpoint /data/ckpt/model.bin --scenes /data/regression.jsonl --out /data/eval.json
```

---

## 目录与文档

- `conf/` — `autolink.pb.conf`、`recorder{,_full,_safety}.pb.txt`、`data_agent.pb.txt`、`cloud_{convert,pipeline}.pb.txt`
- `launch/` — `autoloop.launch`、`cloud_pipeline.launch`、`cloud_convert.launch`、`recorder{,_full}.launch`、`safety.launch`、`replay.launch`（[launch/README.md](launch/README.md)）
- `deploy/` — `prometheus_alerts.yml`、`systemd/autoloop-{recorder,safety,cloud}.service`、`k8s/train-lerobot-job.yaml`
- `autoloop/{common,robot,cloud}/` — 源码根目录（`AUTOLOOP_SRC_ROOT`，统一 `#include "common|robot|cloud/..."`）
- `docs/` — [总览](docs/README.md) · [架构](docs/01_architecture.md) · [流程](docs/02_workflows.md) · [模块](docs/03_modules.md) · [使用](docs/04_usage.md) · [闭环增强](docs/05_ad_inspired_enhancements.md) · [第一性原理](docs/06_first_principles.md) · [主文档](../docs/source/10_autoloop/00_guide.md)
