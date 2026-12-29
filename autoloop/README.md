# Autoloop

机器人端云数据闭环基础设施（C++20 / `autolink` 原生），贯通 **端侧旁路采集 → 云端清洗转换 → 治理构集 → 离线训练 → 闭环评估与签名 OTA** 完整迭代链路。

面向自主导航与策略学习机器人的**长尾故障归因、确定性回放验证、LeRobot 数据资产沉淀、策略防回归迭代与机队安全发版**；端侧以独立进程旁路运行，控制零侵入、安全失效安全（Fail-Closed）。

---

## 闭环拓扑与 L0–L6 分层

```text
[Edge / libautoloop_robot.so]
  L0 Robot Stack ──(BEST_EFFORT 旁路)──► L1 autoloop.recorder (SPSC / 有界滚动窗 / Trigger / Shadow / Zstd MCAP)
  Safety Plane   ──(独立进程隔离)───────► autoloop.recorder safety (Fail-Closed SafetyLatch / SHA-256 Chain / Watchdog)
        │ HTTP PUT + SHA-256 + 策略门禁                        ▲ Ed25519 公钥验签 + Range OTA + 原子回滚
        ▼                                                      │
[Cloud / libautoloop_cloud.so]
  L2 RecordReceiver ─► PrivacyGate(脱敏摘要) ─► Dedup ─► autoloop.convert(因果对齐 → LeRobot v2.1 + MP4)
  L3 MetadataStore(SQLite WAL) ─► AutoLabel / HardExampleMiner ─► DatasetBuilder(分布均衡) + RegressionSet
  L4 离线训练(固定种子 / 血缘绑定) ─► L5 KinematicSimulator 闭环门禁 ─► ModelPublisher(Ed25519) ─► CanaryRollout
  L6 TraceIndex / RootCause / ReplayTools / MonitorBridge
```

| 层级 | 职责边界 | 核心机制 | 落地场景 |
| :--- | :--- | :--- | :--- |
| **L0 执行层** | 物理交互与原始观测生产 | 传感驱动、融合定位、感知跟踪、规划控制（Costmap / A* / BT / MPC） | 机器人在线导航与任务执行，向旁路提供状态、控制量与行为树事件 |
| **L1 采集层** | 非侵入证据捕获与回传 | 旁路订阅、无锁有界缓冲、P0–P3 分级触发、影子分歧、磁盘熔断、Zstd MCAP 与策略上传 | 捕获故障、接管、定位退化等长尾片段，按 Wi-Fi / 充电 / 预算受控回传 |
| **L2 入库转换层** | 合规校验与格式对齐 | SHA-256 核验、ROI 像素脱敏与摘要鉴权、场景去重、零阶保持因果对齐、Protobuf 数值解码与 FFmpeg MP4 编码 | 清洗多机原始录包、剔除冗余与未脱敏帧，生成可训练的 LeRobot v2.1 数据 |
| **L3 数据治理层** | 资产编目与分布约束 | SQLite WAL 索引、自动分级（反例默认 `trainable=false`）、人工复核、难例晋升、均衡构集、锁定回归集 | 隔离错误示范、防止单机/单任务分布坍塌，将线上 P0 故障固化为回归基线 |
| **L4 模型训练层** | 可复现策略产成 | 固定随机种子、版本四元组与数据集血缘绑定、PyTorch / 确定性基线离线训练 | 产出可复现、可审计的策略与感知权重检查点 |
| **L5 评估发布层** | 门禁拦截与安全交付 | 2D 闭环运动学仿真（含碰撞与执行器延迟）、回归门禁、Ed25519 私钥签发、Range 断点续传 OTA、Canary 放量与自动熔断 | 发版前拦截能力退化，线上阶梯放量并在安全越界时原子回滚 |
| **L6 诊断观测层** | 故障定界与复现裁决 | 因果事件图与 BT 根因排序、SIL/HIL 分档回放、动作一致率裁决（`verdict`）、全链路血缘检索 | 线上异常快速归因、离线确定性复现验证并驱动 CI 发布门禁 |
| **安全防线（正交）** | 物理兜底与证据防篡改 | 独立进程 `SafetyMonitor`、原子 `SafetyLatch`、SHA-256 哈希链、`/dev/watchdog`、HIL 双重门禁 | 越速/加速度跳变/`NaN` 即刻闩锁并留存不可篡改事故证据 |

---

## 交付产物（两库两程序）

| 产物 | 路径 | 说明 |
| :--- | :--- | :--- |
| `libautoloop_robot.so` | `build/lib/` | 端侧合并库（`common/proto`、L0 模块、L1 采集/上传、安全监控、L5 `ModelSync`） |
| `libautoloop_cloud.so` | `build/lib/` | 云端合并库（L2 入库/转换/FFmpeg、L3 治理/SQLite/数据集、L5 仿真/发布/HTTP、L6 诊断） |
| `autoloop.recorder` | `build/bin/` | 端侧 CLI（旁路录包、`safety`、`replay`、`upload`、`convert`、`verdict`、`gate`、`verify-chain`） |
| `autoloop.convert` | `build/bin/` | 云端 MCAP → LeRobot v2.1 转换与侧车完整性校验 CLI |

---

## 核心设计原则与工程收益

- **非侵入与有界资源**：`BEST_EFFORT` + `KEEP_LAST` 旁路订阅、缓存行对齐无锁 `SpscRingBuffer`、异步落盘与 CPU 核亲和性隔离；$O(1)$ 内存流式 SHA-256 / HTTP 传输消除大文件 OOM；`DiskGuard` 按 P3→P2→P1 驱逐旧包并永久保护 P0 安全证据。
- **失效安全（Fail-Closed）**：任意状态异常、文件损坏、验签失败或未脱敏帧均默认阻断；`SafetyLatch` 与 `ModelSync` 均采用临时文件原子 `rename` 切换，杜绝半写入状态。
- **严格因果律（No Look-Ahead Leakage）**：离线转换默认采用零阶保持因果对齐（`AlignCausal`），禁止未来观测配对历史动作，避免离线虚高、真机振荡。
- **外层反馈稳定**：失败与接管样本默认不直接进入模仿学习；`DatasetBalancePolicy` 约束单机/单任务占比；人审 P0 难例自动晋升锁定种子 `RegressionSet`，形成能力防回归棘轮。
- **非对称 PKI 与灰度熔断**：云端 OpenSSL **Ed25519** 私钥签名、端侧仅持 32 字节公钥验签（单机失陷无法伪造全车队模型）；`Shadow → 5% → 25% → 50% → 100%` 阶梯放量，MPD 零容忍自动熔断并原子回滚。
- **全链路确定性溯源**：支持由线上模型反向定位至原始现场：`模型 Ed25519 签名/SHA → 数据集 SHA → Episode SHA → 原始 MCAP + 版本四元组（policy / env / git_sha / seed）`。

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
AUTOLOOP_CONVERT_IN=/in/ep AUTOLOOP_CONVERT_OUT=/out/ds autolink launch start cloud_convert.launch
```

### 3. 离线工具链

```bash
autoloop.recorder verify-chain -i /tmp/autoloop/records/safety/chain.bin
autoloop.recorder upload -s /tmp/autoloop/records/episodes -d /data/inbox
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
- `launch/` — `autoloop.launch`、`recorder{,_full}.launch`、`safety.launch`、`replay.launch`、`cloud_convert.launch`（[launch/README.md](launch/README.md)）
- `autoloop/{common,robot,cloud}/` — 源码根目录（`AUTOLOOP_SRC_ROOT`，统一 `#include "common|robot|cloud/..."`）
- `docs/` — [总览](docs/README.md) · [架构](docs/01_architecture.md) · [流程](docs/02_workflows.md) · [模块](docs/03_modules.md) · [使用](docs/04_usage.md) · [闭环设计](docs/05_closed_loop_design.md) · [第一性原理](docs/06_first_principles.md) · [主文档](../docs/source/10_autoloop/00_guide.md)
