# ROS 2 集成

本栈不依赖 ROS 2 运行，但需要时能与它对接。三种方式的代价差别很大：**离线数据转换零运行期代价，
跨主机 RTPS 只在需要时启用，运行期桥接要付两套运行时的开销**。把「能对接」当成「应该对接」，
最常见的后果是在控制回路上多出一层转换。

## 问题与适用场景

需要 ROS 的场景其实很具体：拿现成数据集做算法对比、与其他团队的系统对接、复用某个只有 ROS 版本
的节点。不需要的场景也很具体：单机导航、追求最低延迟。区分清楚，就能避开「为了标准化而拖慢自己」。

| 需求 | 选哪条路 | 代价 |
|---|---|---|
| 用公开数据集验证 SLAM | A 离线转换 | 无运行期代价 |
| 多台机器协同 | B 跨主机 RTPS | 编译开启 FastDDS |
| 对接现成 ROS 节点 | C 运行期桥接 | 两套运行时 |
| 只想用 RViz 看数据 | 用 autoviz | 零额外 |
| 追求最低控制延迟 | 都不选 | 桥接会加一层拷贝 |

## 三条路径

![三种集成方式的分岔：离线转换、桥接进程、直接链接](images/fig_ros_paths.png)

### A 离线转换（最常用）

把 ROS bag 转成 autolink 的 `.record`，然后像本地录制一样回放。这条路没有任何运行期组件，也不影响
实时性——转换一次，之后完全是本栈的数据流。

```bash
cd /workspace/autonomy/src/autonomy
python3 -m autonomy.tools.rosbag convert scene.bag --preset backpack_2d
python3 -m autonomy.tools.rosbag info scene.record
```

### B 跨主机 RTPS

同机跨进程走共享内存，跨主机才需要 RTPS。它由构建开关决定，默认不开：

```bash
cmake -DAUTOLINK_ENABLE_FASTDDS=ON …
```

开启后由三个环境变量控制：

| 变量 | 默认（`setup.bash` 里） | 作用 |
|---|---|---|
| `AUTOLINK_DOMAIN_ID` | 80 | 域号，两端必须一致 |
| `AUTOLINK_IP` | 127.0.0.1 | 参与发现的地址 |
| `AUTOLINK_TOPOLOGY_BACKEND` | 本地文件 | 选 `rtps` 时走 DDS 发现 |

选 `rtps` 但构建里没开 FastDDS 时，工厂会直接报 `AUTOLINK_TOPOLOGY_BACKEND=rtps requires ...`，不会静默
回退——这条错误比「跨主机连不上」好排查得多。

同机部署时**不要**为了「统一」而全员走 RTPS：共享内存路径在单机上是数量级的优势。

### C 运行期桥接

桥接进程两侧各有一套运行时，开销是两者之和。它的正确位置是系统边界：

一句话概括：桥接适合放在系统边界，不适合放在控制回路里。

部署时把它当独立进程：可单独重启、单独限流、单独下线。放进控制回路中间，延迟会上升一个量级。

## bag 转换工具

![rosbag 工具的八个子命令：转换与检查各占一半](images/fig_bag_convert.png)

`autonomy.tools.rosbag` 是一个多子命令工具，八个子命令覆盖「转换 + 检查」：

| 子命令 | 作用 |
|---|---|
| `convert` | ROS1 `.bag` → autolink `.record` |
| `info` | 打印 bag 或 record 的通道、类型、条数 |
| `dump` | 逐条打印消息内容 |
| `sample` | 抽样打印 |
| `stats` | 通道体积统计 |
| `tf-stats` | TF 树与频率统计 |
| `extract-trajectory` | 抽轨迹便于评估 |
| `list-types` | 列出已映射的 ROS 类型与对应 proto |

三个现成预设放在 `presets/*.json`：

| 预设 | 内容 |
|---|---|
| `backpack_2d` | `imu` + `horizontal_laser_2d`，并把后者重映射为 `echoes_1` |
| `vbr` | MV / Ouster 点云 + IMU |
| `hilti` | Hilti 场景 |

预设只是「话题白名单 + 重映射」的 JSON，写自己的一份即可：

```json
{
  "topics": ["imu", "horizontal_laser_2d"],
  "topic_remap": { "horizontal_laser_2d": "echoes_1" }
}
```

## 三处必须知道的差异

| 项 | 默认行为 | 为什么 |
|---|---|---|
| 通道名前导斜杠 | **去掉** | autolink 通道名不带 `/`；要保留加 `--leading-slash` |
| 压缩方式 | **lz4** | 与 C++ recorder 的 `none` 不同，但 record 头里写明压缩方式，回放不受影响 |
| 未知类型 | **报错** | 该 ROS 类型没有对应 proto；确认可丢时加 `--skip-unsupported` |

压缩这一项最容易被误判成「文件坏了」：同一个 `.record`，转换工具写 `lz4`、C++ 录制写 `none`，
两者都能回放，只是头字段不同。对账时看头里的压缩类型，别按文件大小猜。

另一条实用参数是时间裁剪：

```bash
python3 -m autonomy.tools.rosbag convert scene.bag \\
  --start-offset-sec 120 --duration-sec 60 --max-messages 5000
```

这三个参数分别用于「跳过开头、只取一段、只转若干帧」，做冒烟验证时先跑 5000 帧比整包转换快得多。

## 会话中的 ROS 环境

需要 ROS 时，环境脚本可以代为加载：

```bash
export AUTONOMY_SETUP_ROS=1
source scripts/setup_environment.bash
```

这是**环境脚本的一次性动作**，不是进程开关。不设它不影响任何运行期功能；设了它会让 `PATH` 与库
搜索路径里出现 ROS 的一份，第三方库可能因此取到另一个版本。只在确实要跑 ROS 节点或使用 ROS 工具
时打开。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["ROS 1 .bag"] -->|convert| B["autolink .record"]
  B -->|replay.launch| C["本栈通道"]
  D["别的机器"] -->|RTPS| C
  C -->|桥接进程| E["ROS 2 话题"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C data
  class A,B,D,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--preset` | str，无 | 用现成话题白名单 | 不指定时按全部话题转，容易撞未知类型 |
| `--topics` | list[str]，无 | 话题白名单 | 漏了关键话题则数据不全 |
| `--topic-remap` | list[str]，无 | 话题重映射 | 下游订阅名对不上 |
| `--leading-slash` | flag，关 | 保留 `/` 前缀 | 打开后 autolink 侧订阅不到 |
| `--compress` | choices，`lz4` | 写入 record 的压缩方式 | 无（回放自动识别） |
| `--skip-unsupported` | flag，关 | 跳过无 proto 的类型 | 打开时静默丢数据 |
| `--max-messages` | int，无 | 只转前 N 条 | — |
| `AUTOLINK_ENABLE_FASTDDS` | CMake BOOL，关 | 编译期开关 | 未开时选不到 RTPS 后端 |
| `AUTOLINK_DOMAIN_ID` | 环境变量（uint32），80 | RTPS 域号 | 两端不一致时互相发现不到 |

## 使用指南

先看 bag 里有什么，再决定怎么转：

```bash
python3 -m autonomy.tools.rosbag info scene.bag
python3 -m autonomy.tools.rosbag list-types
```

按预设转换并回放：

```bash
python3 -m autonomy.tools.rosbag convert scene.bag --preset backpack_2d -o scene.record
autolink recorder info scene.record
autolink launch start replay.launch
```

判据是回放后通道有数据且频率接近原始 bag：

```bash
autolink channel hz /echoes_1
autolink channel hz /imu
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 转换报未知类型 | 该 ROS 类型无 proto | 先 `list-types` 核对，确认可丢再加 `--skip-unsupported` |
| 回放后下游收不到 | 通道名带了 `/` | 去掉 `--leading-slash` |
| 话题名对不上 | 缺重映射 | 用预设或 `--topic-remap` |
| 跨主机收不到数据 | RTPS 未编译或域号不同 | 检查构建开关与 `AUTOLINK_DOMAIN_ID` |
| 报 `rtps requires ...` | 选了 rtps 但没开 FastDDS | 重编，或改回本地拓扑 |
| 控制延迟升高 | 把桥接放进了热路径 | 移出控制回路 |
| `AUTONOMY_SETUP_ROS=1` 后编不过 | 库路径里出现 ROS 的第三方版本 | 新开 shell，不 source ROS |

## 小结

三条路按代价排序：离线转换（零运行期代价）→ 跨主机 RTPS（构建开关 + 域号）→ 运行期桥接（两套
运行时）。bag 转换工具有八个子命令、三个预设，三处默认差异是去前导斜杠、lz4 压缩、未知类型报错。
`AUTONOMY_SETUP_ROS` 只影响 source 那一刻，不是运行期开关。

## 延伸阅读

- 回放与录制命令：[录制与回放](../18_Tools/04_rosbag.md)
- 通道的三种传输：[通道](../03_Communication/03_channel.md)
- 环境变量全表：[环境变量](04_environment.md)
- 与主流框架的取舍：[框架综述](../05_Framework/16_survey.md)

接下来读：[运行验证](07_verification.md)。
