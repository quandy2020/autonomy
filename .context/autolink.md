# Autolink Context（本次会话结论）

> 范围：autolink 相对 ROS 2（Fast DDS / Cyclone DDS）性能评测、iceoryx 风格优化、零拷贝复测、三方对比文档与图表。  
> 产物：`autolink/docs/autolink_vs_ros/`（README + PNG + `data/`）。  
> 日期：2026-12-10。

---

## 1. 目标与基线

| 项 | 约定 |
|----|------|
| 对比对象 | autolink · Fast DDS（`rmw_fastrtps_cpp`）· Cyclone DDS 0.10.5（`rmw_cyclonedds_cpp`） |
| 指标 | 3 次重复的 **中位数**；禁止手编数字 |
| 同进程 / 跨进程 | inproc = INTRA（autolink）或同进程 ROS 2；xproc = SHM / DDS 本机 |
| RTPS | 本构建 `AUTOLINK_ENABLE_FASTDDS=0`，HYBRID 仅 INTRA + SHM |
| 图上画的标签 | `PLOT_LABELS = (autolink, fastrtps, cyclone)`；`*_ipc_*` 保留不画 |

对外文档入口：[`autolink/docs/autolink_vs_ros/README.md`](../autolink/docs/autolink_vs_ros/README.md)。

---

## 2. 环境与安全红线

| 项 | 值 / 规则 |
|----|-----------|
| 机器 | i9-14900K，32 逻辑核，Linux 7.0.0，**未绑核** |
| 镜像 | `autonomy.platform.x86_64.nvidia:latest` |
| 评测容器 | `autolink_bench_iso`：`--ipc=private --shm-size=8g --entrypoint=""` |
| 挂载 | `/home/quandy/workspace/github/autonomy` → `/workspace/autonomy` |
| 隔离构建 | `/tmp/autolink_opt_build`（Release）；基准二进制 `/tmp/bench_build` |
| 绘图 | 宿主机：`PYTHONNOUSERSITE=1 /usr/bin/python3`（matplotlib 3.6.3） |

**硬约束（勿违反）：**

1. **不要**动正在跑的 `SpaceHero` 容器  
2. **不要**覆盖 `/workspace/autonomy/build/autonomy/lib/libautolink.so`  
3. `ipcrm --all` **只**能在 `--ipc=private` 容器内执行  
4. 轮次间清理 `/dev/shm/fastrtps_*`、`/dev/shm/cyclonedds_*`

---

## 3. 数据布局

目录：`autolink/docs/autolink_vs_ros/data/`

| 前缀 | 含义 |
|------|------|
| `autolink_{inproc,xproc}_r{1,2,3}.json` | autolink 主矩阵 |
| `fastrtps_{inproc,xproc,ipc_inproc}_r{1,2,3}.json` | Fast DDS（原 `ros2_*` 备份改名） |
| `cyclone_{inproc,xproc,ipc_inproc}_r{1,2,3}.json` | Cyclone DDS（同机随后一次） |
| `zero_copy_r{1,2,3}.txt` | 跨进程零拷贝 stdout（`zero_copy_bench`） |
| `ros2_*.json` / 各类 `.log` | 最近一次 ROS 跑的原始输出（Cyclone 覆盖过 `ros2_*`） |

命名约定：`<label>_<mode>_r<rep>.json`。跑 Cyclone 前必须先把 Fast DDS 结果拷走并改名为 `fastrtps_*`，否则会被覆盖。

图表：

| 文件 | 内容 |
|------|------|
| `0_summary.png` | 相对 Fast / Cyclone 的加速比（对数横轴，双条） |
| `1_pubsub_latency.png` | pub/sub 延迟 |
| `2_pubsub_throughput.png` | pub/sub 吞吐 |
| `3_service.png` | Service |
| `4_action.png` | Action |
| `5_params_coldstart_serialization_memory.png` | 参数 / 冷启动 / 序列化 / RSS |
| `6_zero_copy.png` | protobuf SHM vs Loan/Publish/Take |

---

## 4. 主矩阵结论（摘要）

数值均为 3 次中位数；顺序一律 **autolink / Fast DDS / Cyclone**。

### 4.1 延迟（RTT/2）

| 场景 | 数值 |
|------|------|
| 同进程 16 B p50 | 3.1 / 10.7 / 8.7 µs |
| 同进程 1 MiB p50 | 17.5 / 178 / 827 µs |
| 跨进程 1 MiB p50 | 198 / 608 / 822 µs |
| 跨进程 1 MiB p99 | 274 µs / 5.8 ms / 2.0 ms |

### 4.2 吞吐

| 场景 | 数值 |
|------|------|
| 同进程 1 KiB | 412k / 24.5k / 236k msg/s |
| 跨进程 1 KiB | 402k / 28.7k / 261k |
| 同进程 1 MiB | 32.2k / 9.4k / 11.6k |
| 跨进程 1 MiB | 8.3k / 1.6k / 235（Cyclone 未走 SHM） |

### 4.3 Service / Action

| 场景 | 数值 |
|------|------|
| Service 16 B RTT 同进程 | 7.6 / 30 / 21 µs |
| 4 client 同进程 | 545k / 31k / 100k req/s |
| 16 client | autolink 486k–608k、0 失败；Fast 失败 18；Cyclone 失败 13–15 |
| Action 4 client 吞吐 | 46k / 754 / 305 goals/s（跨进程 40k / 815 / 289） |
| Action 加速比（相对 Fast / Cyclone） | 同进程约 60× / 150×；跨进程约 49× / 138× |

### 4.4 其它

| 场景 | 数值 |
|------|------|
| 冷启动同进程 | 0.13 / 0.81 / 0.62 ms |
| 冷启动跨进程 | 0.10 / 1.78 / 1.65 ms |
| 峰值 RSS 同进程 | 39 / 115 / 32 MiB |
| 峰值 RSS 跨进程 client | 207 / 240 / 510 MiB |

**总判**：相对两套 DDS，README 中列出的 15 项加速比均 > 1×，0 失败。Cyclone 同进程 RSS 更低；跨进程小包投递率两套 DDS 高于 autolink。

---

## 5. 零拷贝（本会话修正）

### 5.1 问题

旧图 `Loan / Publish / Take` 曲线起伏（17.1 → 7.6 µs）来自 **单次手抄硬编码**，不是稳定趋势。用户判断正确：零拷贝路径应对 payload **近似水平线**。

### 5.2 复测结果（3 轮 p50 中位数，跨进程单向）

| Payload | Loan / Publish / Take | protobuf SHM | 加速比 |
|---------|----------------------|--------------|--------|
| 64 B | 10.8 µs | 12.8 µs | 1.2× |
| 64 KiB | 12.5 µs | 19.9 µs | 1.6× |
| 1 MiB | 12.5 µs | 205.8 µs | 16× |
| 4 MiB | 10.8 µs | 759.2 µs | 70× |
| 10 MiB | 10.5 µs | 1480.8 µs | 141× |

- Loan 落在 **10.5–12.5 µs**，与 payload 无关；档间 ±1–2 µs 为未绑核测量抖动  
- `plot_zero_copy` 改为读 `data/zero_copy_r*.txt`：实线 = 中位数，阴影 = min–max  
- 阈值阈值阈值：**零拷贝复测用的是含第 6 节优化的 `/tmp/autolink_opt_build`；主矩阵 JSON 仍是优化前构建** — 两套版本未对齐

### 5.3 阈值阈值

```
Loan(sz) → 写 seq/哨兵字节 → Publish → 对端 Take/回调 echo → 回程
计时 = (t1 - t0) / 2   # 单向
大包只碰首尾字节，不 memcpy 整块
```

阈值：`kZeroCopyLoanMinBytes = 64 KiB`。低于阈值时 `HybridTransmitter::Loan` 回退本地 `Transmitter::Loan`（不走 SHM loan）。

---

## 6. 本会话落地的四项优化（iceoryx 风格）

均已改源码；隔离编译通过。**尚未**用优化库重跑主矩阵 JSON。

| # | 改动 | 位置 | 要点 |
|---|------|------|------|
| 1 | 协程批量 drain | `croutine/routine_factory.hpp` | `kRoutineDrainBatch = 64`；满批 `Yield(READY)`，否则 `DATA_WAIT` |
| 2 | Notifier 非阻塞排空 | `condition_notifier.*`、`notifier_base.hpp`、`shm_dispatcher.cpp` | `TryListen`；Linux futex 不变；非 Linux 用 `notifier_v4_portable` + mutex/cond |
| 3 | Action feedback 直写 wire | `action/internal_types.hpp` | `FeedbackMessage::SerializeToArray` 手写 varint/uuid/bytes，免一层 envelope |
| 4 | 小消息 Loan 阈值 | `message_traits.hpp`、`hybrid_transmitter.hpp` | `< 64 KiB` 不走 SHM loan，避免小包零拷贝负收益 |

实现侧既有能力（文档「实现」五条，未在本会话新写）：

1. `Loan` / `Publish` / `Take`：POD / `ZeroCopyBuffer` 在 SHM chunk 原地写  
2. 有界 CAS 分配；64 B 对齐；`generation` 防 ABA  
3. 每进程独立 futex，只唤醒已订阅等待者  
4. 单通道取出即释放；带回调 Reader 只留最新  
5. 无订阅者不写 SHM；Service 响应不做全量 reader 扫描

---

## 7. 关键文件

| 路径 | 职责 |
|------|------|
| `autolink/benchmark/common/bench_common.hpp` | 共用统计 / JSON / 参数 |
| `autolink/benchmark/autolink/autolink_bench.cpp` | autolink 主基准 |
| `autolink/benchmark/ros2/ros2_bench/` | ROS 2 主基准（rclcpp / rclcpp_action） |
| `autolink/benchmark/autolink/zero_copy_bench.cpp` | 跨进程 protobuf vs Loan |
| `autolink/benchmark/build_in_container.sh` | 编 `autolink_bench`、`zero_copy_bench`、`ros2_bench`；支持 `AUTOLINK_BUILD` / `AUTOLINK_LIB_DIR` |
| `autolink/benchmark/run_benchmark.sh` | 矩阵跑法；默认 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`；`LABELS` 可滤 |
| `autolink/benchmark/plot_results.py` | 读 JSON + `zero_copy_r*.txt` → PNG |
| `autolink/docs/autolink_vs_ros/README.md` | 中文对比文档（图后短注） |
| `autolink/croutine/routine_factory.hpp` | 批量 drain |
| `autolink/transport/shm/condition_notifier.{hpp,cpp}` | TryListen / 可移植唤醒 |
| `autolink/transport/dispatcher/shm_dispatcher.cpp` | 内层 `TryListen` 排空 |
| `autolink/action/internal_types.hpp` | feedback 直序列化 |
| `autolink/message/message_traits.hpp` | `kZeroCopyLoanMinBytes` |
| `autolink/transport/transmitter/hybrid_transmitter.hpp` | Loan 阈值回退 |
| `autolink/message/zero_copy_buffer.hpp` | 零拷贝缓冲类型 |

---

## 8. 复现

```bash
# 隔离容器（示例）
docker run -d --name autolink_bench_iso --ipc=private --shm-size=8g --entrypoint="" \
  -v /home/quandy/workspace/github/autonomy:/workspace/autonomy \
  autonomy.platform.x86_64.nvidia:latest sleep infinity

# 库（勿写进 build/autonomy）
cmake -S /workspace/autonomy/src/autonomy/autolink -B /tmp/autolink_opt_build \
  -DCMAKE_BUILD_TYPE=Release \
  -DAUTOLINK_BUILD_TEST=OFF -DAUTOLINK_BUILD_TOOLS=OFF \
  -DAUTOLINK_BUILD_CLI=OFF -DAUTOLINK_BUILD_EXAMPLES=OFF \
  -DAUTOLINK_BUILD_PYTHON=OFF -DAUTOLINK_BUILD_DOCS=OFF
cmake --build /tmp/autolink_opt_build -j"$(nproc)" --target autolink

# 基准二进制
WS=/workspace/autonomy OUT=/tmp/bench_build \
  AUTOLINK_BUILD=/tmp/autolink_opt_build \
  AUTOLINK_GEN_INC=/tmp/autolink_opt_build/autolink \
  AUTOLINK_LIB_DIR=/tmp/autolink_opt_build/lib \
  bash src/autonomy/autolink/benchmark/build_in_container.sh

# Fast DDS
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
BUILD=/tmp/bench_build \
RESULTS=$WS/src/autonomy/autolink/docs/autolink_vs_ros/data REPS=3 \
  bash src/autonomy/autolink/benchmark/run_benchmark.sh
# 随后将 ros2_*.json 改名为 fastrtps_*

# Cyclone（需 apt 装 ros-humble-rmw-cyclonedds-cpp）
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
BUILD=/tmp/bench_build \
RESULTS=$WS/src/autonomy/autolink/docs/autolink_vs_ros/data REPS=3 \
  bash src/autonomy/autolink/benchmark/run_benchmark.sh
# 将 ros2_*.json 改名为 cyclone_*

# 零拷贝
for r in 1 2 3; do
  /tmp/bench_build/zero_copy_bench --role=server & SPID=$!; sleep 2
  /tmp/bench_build/zero_copy_bench \
    > src/autonomy/autolink/docs/autolink_vs_ros/data/zero_copy_r$r.txt
  kill $SPID; wait $SPID 2>/dev/null
done

# 出图（宿主机）
PYTHONNOUSERSITE=1 /usr/bin/python3 \
  src/autonomy/autolink/benchmark/plot_results.py \
  --data src/autonomy/autolink/docs/autolink_vs_ros/data \
  --out src/autonomy/autolink/docs/autolink_vs_ros
```

ROS 2：`MultiThreadedExecutor` 4 线程、Reentrant callback group、`ROS_DOMAIN_ID=77`、`ROS_LOCALHOST_ONLY=1`。Cyclone 未设 `CYCLONEDDS_URI`，未启 iceoryx RouDi。机器非独占，重复间约 ±10–20%。

---

## 9. 文档与绘图约定（本会话定型）

1. 中文、条例化、短注跟在每张图后，突出三方对比  
2. 能用折线的用折线；加速比用水平条 + **对数**横轴（1× = 持平）  
3. 配色固定：`autolink #1f77b4` · `fastrtps #ff7f0e` · `cyclone #9467bd`  
4. 页面宽 `PAGE_W = 10.4`，`layout="constrained"`，无顶/右边框  
5. 零拷贝图禁止再硬编码；必须解析 `zero_copy_r*.txt`

---

## 10. 待办 / 已知缺口

1. **版本对齐**：用 `/tmp/autolink_opt_build`（含四项优化）重跑 `autolink_*` 主矩阵，再刷新 README 数字与 `0–5` 图  
2. 可选：绑核 + 加大 `zero_copy_bench` 迭代，进一步压平 Loan 抖动  
3. Cyclone 跨进程 1 MiB 吞吐极低（未走 SHM / 无 RouDi）——对比解读时需标明，勿当「同条件 SHM」  
4. 跨进程小包投递率 autolink 低于两套 DDS——未在本会话专项优化

---

## 11. 勿回归清单

1. **不要**在 `plot_results.py` 里手写零拷贝延迟数字  
2. **不要**在宿主机或共享 IPC 命名空间执行 `ipcrm --all`  
3. **不要**覆盖 SpaceHero 使用的 `build/autonomy/lib/libautolink.so`  
4. **不要**在未备份 Fast DDS `ros2_*.json` 的情况下直接跑 Cyclone（会覆盖）  
5. **不要**把 `fastrtps_ipc_*` / `cyclone_ipc_*` 画进主对比图（`PLOT_LABELS` 已排除）  
6. **不要**对 `< 64 KiB` 的消息强制 SHM `Loan`（阈值回退是有意的）  
7. **不要**把优化后零拷贝数字与优化前主矩阵数字混称为「同一次构建」

---

## 12. 话题 / 命令速查

| 需求 | 命令或路径 |
|------|------------|
| 对比文档 | `autolink/docs/autolink_vs_ros/README.md` |
| 原始数据 | `autolink/docs/autolink_vs_ros/data/` |
| 出图 | `plot_results.py --data …/data --out …/autolink_vs_ros` |
| 滤标签 | `LABELS=autolink,ros2 REPS=3 bash run_benchmark.sh` |
| 冒烟 | `QUICK=1 REPS=1 bash run_benchmark.sh` |
| 换 RMW | `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 或 `rmw_cyclonedds_cpp` |
