# Autoloop

面向具身智能与移动机器人的 **L0–L6 端云数据闭环引擎**（C++20 / `autolink` 原生）。严格以旁路观测（Bypass）与独立进程隔离运行，**零侵入主控制栈**，永不发布 `/cmd_vel`。

---

## 定位与闭环拓扑

```text
[Edge / libautoloop_robot.so]
  L0 Autonomy Stack ──(BEST_EFFORT 旁路)──► L1 autoloop.recorder (SPSC / 滚动窗 / Trigger / Shadow / Zstd MCAP)
                                           L4 autoloop.recorder safety (独立进程 / Fail-Closed SafetyLatch / HashChain)
        │ HTTP PUT + SHA-256 + 策略门禁                        ▲ Ed25519 公钥验签 + Range OTA + Canary 回滚
        ▼                                                      │
[Cloud / libautoloop_cloud.so]
  L2 RecordReceiver ─► PrivacyGate(ROI 脱敏摘要) ─► Dedup ─► autoloop.convert(严格因果对齐 → LeRobot v2.1 + MP4)
  L3 MetadataStore(SQLite WAL) ─► AutoLabel / HardExampleMiner ─► DatasetBuilder(均衡策略) + RegressionSet
  L4/L5 离线训练 ─► KinematicSimulator 闭环评估 ─► ModelPublisher(Ed25519 签发) ─► CanaryRollout
  L6 TraceIndex / RootCause / ReplayTools / MonitorBridge
```

**L0–L6 分层架构与功能场景**：

| 层级 | 分层定位 | 核心能力 | 典型场景 |
| :--- | :--- | :--- | :--- |
| **L0** | 机器人执行层 | 传感驱动、融合定位、感知跟踪、规划控制（Costmap / A* / BT / MPC） | 真机自主导航与执行，向旁路输出实时状态与控制指令 |
| **L1** | 端侧旁路采集层 | 旁路监听、无锁有界缓冲、分级触发、影子分歧、磁盘熔断、Zstd MCAP 落盘与策略回传 | 无侵入捕获故障、接管、定位退化等高价值片段并按带宽策略上传 |
| **L2** | 云端入库与转换层 | 哈希校验、像素脱敏鉴权、场景去重、因果对齐（`AlignCausal`）、数值解码与 MP4 编码 | 原始录包合规清洗、去冗余，无损转为可训练的 LeRobot v2.1 数据 |
| **L3** | 数据治理与资产层 | SQLite WAL 索引、自动标注、人工复核、难例晋升、均衡构集、锁定回归集 | 隔离错误示范、抑制分布坍塌，将线上故障沉淀为永久防回归基准 |
| **L4** | 训练与独立安全层 | 云端固定种子可复现训练；端侧独立进程监控越界/跳变/`NaN`，置位 `SafetyLatch` 与哈希链 | 产出可追溯策略权重；物理安全兜底与不可篡改事故存证 |
| **L5** | 仿真评估与灰度发版层 | 2D 闭环运动学仿真、回归门禁、Ed25519 签发、断点续传 OTA、Canary 放量与自动熔断 | 发版前拦截回归缺陷，线上阶梯放量并在安全越界时秒级回滚 |
| **L6** | 根因诊断与可观测层 | 因果图与 BT 归因、SIL/HIL 分档回放、回放裁决（`verdict`）、全链路血缘反查 | 线上异常快速定界归因，离线 1:1 复现验证并驱动 CI 门禁 |

**交付产物（两库两程序）**：

| 产物 | 路径 | 职责 |
| :--- | :--- | :--- |
| `libautoloop_robot.so` | `build/lib/` | 端侧合并库（`common/proto`、L0 模块、L1 录包/数据代理/上传、L4 安全监控、L5 `ModelSync`） |
| `libautoloop_cloud.so` | `build/lib/` | 云端合并库（L2 入库/转换/FFmpeg、L3 治理/SQLite/数据集、L5 仿真/发布/HTTP、L6 诊断） |
| `autoloop.recorder` | `build/bin/` | 端侧 CLI（录包、`safety`、`replay`、`upload`、`convert`、`verdict`、`gate`、`verify-chain`） |
| `autoloop.convert` | `build/bin/` | 云端 MCAP → LeRobot v2.1 转换与完整性校验 CLI |

---

## 核心优势

- **控制零侵入与有界资源**：`BEST_EFFORT` + `KEEP_LAST` 旁路订阅、缓存行对齐无锁 `SpscRingBuffer`、异步落盘与 CPU 亲和性隔离；$O(1)$ 内存流式 SHA-256 / HTTP 传输；`DiskGuard` 按 P3→P2→P1 淘汰旧包并永久保护 P0 安全证据。
- **失效安全（Fail-Closed）**：独立进程 `SafetyMonitor` 监测超速、合速度、加速度跳变与 `NaN/Inf`，越界即置位原子 `SafetyLatch` 并落盘防篡改哈希链；HIL 强制 `HIL_ARMED=1` 与未闩锁双重门禁；支持 `/dev/watchdog` 看门狗。
- **高价值筛选与严格因果**：支持 P0–P3 分级触发、动态 Trigger Campaign 与影子模式分歧捕捉；默认零阶保持因果对齐（`AlignCausal`），消除 Look-Ahead Leakage；原生解码 Protobuf 数值张量并支持 FFmpeg MP4 编码。
- **防回归棘轮与分布均衡**：失败/接管轨迹默认隔离（`trainable=false`），`DatasetBalancePolicy` 抑制单机/单任务垄断；人审确认 P0 难例自动晋升锁定种子 `RegressionSet`。
- **非对称 PKI OTA 与灰度熔断**：云端 OpenSSL **Ed25519** 私钥签发清单，端侧仅凭 32 字节公钥验签；`Shadow → Canary 5% → 25% → 50% → 100%` 阶梯放量，MPD 零容忍自动熔断并原子回滚。
- **端到端血缘可追溯**：`模型 SHA / Ed25519 签名 ← 数据集 SHA ← Episode SHA ← 原始 MCAP + 版本四元组（policy / env / git_sha / seed）`。

---

## 快速上手

### 1. 编译与全量验证

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build -j$(nproc)
cd build && ctest --output-on-failure -j$(nproc)
python3 ../autoloop/cloud/training/eval/run_e2e_check.py
```

### 2. `autolink` 原生启动与参数加载

```bash
# 从 autonomy 根目录设置路径（autolink 按 AUTOLINK_PATH / AUTOLINK_CONF_PATH / AUTOLOOP_CONF_PATH 解析 .pb.conf 与 .pb.txt）
export PATH=$PWD/autoloop/build/bin:$PWD/build/bin:$PATH
export AUTOLINK_PATH=$PWD/autoloop
export AUTOLINK_CONF_PATH=$PWD/autoloop/conf
export AUTOLOOP_CONF_PATH=$PWD/autoloop/conf
export AUTOLINK_LAUNCH_PATH=$PWD/autoloop/launch

# 可选：注入准入版本四元组（缺失任意字段自动进入 diagnostics/）
export AUTONOMY_POLICY_VERSION=nav_v2.1 AUTONOMY_ENV_VERSION=office_v1 AUTONOMY_SEED=42 AUTONOMY_GIT_SHA=$(git rev-parse --short HEAD)

# 启动端侧双进程（L1 旁路录包 + L4 独立安全监控）
autolink launch start autoloop.launch
# 优雅停止（SIGINT 刷盘封口）
autolink launch stop autoloop.launch
```

常用 Launch：

```bash
autolink launch start recorder.launch        # 仅 L1 旁路录包 (conf/recorder.pb.txt)
autolink launch start recorder_full.launch   # 全量录包会话 (conf/recorder_full.pb.txt)
autolink launch start safety.launch          # 仅 L4 独立安全监控 (conf/recorder_safety.pb.txt)
AUTOLOOP_REPLAY_MCAP=/path/ep.mcap autolink launch start replay.launch
AUTOLOOP_CONVERT_IN=/in/ep AUTOLOOP_CONVERT_OUT=/out/ds autolink launch start cloud_convert.launch
```

### 3. 常用离线 CLI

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
