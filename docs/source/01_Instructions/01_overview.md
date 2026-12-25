# 系统概览

autonomy 0.4.0 是一套面向移动机器人整机的 C++20 软件栈：一个消息集、一个 IPC 运行时、
一组按职责切分的业务域，以及围绕它们的可视化、仿真、操作与运维工具。

一句话概括它的设计取向：**把 ROS 2 生态里「能用的东西」按量产需要重新实现一遍，
保留概念，去掉运行时依赖。**

## 问题定义

移动机器人整机软件要同时解决四类问题，任何一类缺失都会导致「演示能跑、量产不能上」：

| 问题 | 典型故障 | 本栈的解法 |
|---|---|---|
| 实时性 | 感知与控制在同一进程抢 CPU，控制周期抖动 | 域拆进程，通道可跨进程，周期任务独立调度 |
| 可裁剪 | 上车镜像 4 GB，一半是没用到的模块 | 域级编译开关，默认只编核心域 |
| 可诊断 | 出问题只能看一个大日志 | 每域独立日志与指标，通道有录制回放 |
| 可移植 | x86 调通，ARM 板端编不过 | 纯 C++20 + 少量可选第三方，x86/ARM 同一套构建 |

这四条决定了后面的所有结构：为什么按域拆、为什么自研通信、为什么坚持 protobuf。

## 能力地图

业务域位于 `autonomy/<domain>`，共十五个。每个域至少产出一个库 `autonomy_<domain>`；
需要独立运行的域再加一个可执行文件 `autonomy.<domain>`，只出库的域（`map`、`sensor`、
`prediction`）由别的进程加载。

![十五个目录与三种产物形态](images/fig_domains.png)

看图的方法：三种底色分别对应底座与坐标、行走与理解、业务与对外；每张卡片的第三行
写的是产物形态，只有标了「库 + 进程」的域才会出现在 `build/<preset>/bin` 里。

`tools` 是里面唯一没有 `CMakeLists.txt` 的目录，所以它没有 `AUTONOMY_BUILD_TOOLS` 开关——
14 个域各有一个开关，全部缺省 ON。

| 域 | 目录 | 职责 | 关键接口 |
|---|---|---|---|
| 定位 | `localization` | 激光/视觉 SLAM，位姿输出 | `map → odom` 变换、`Odometry` |
| 地图 | `map` | 栅格、代价地图、ESDF、语义层 | `Costmap2D`、`GridMap` |
| 规划 | `planning` | 全局规划、局部规划、路径优化 | `Plan`、`Trajectory` |
| 控制 | `control` | 路径跟随、速度指令 | `cmd_vel`、控制器插件 |
| 感知 | `perception` | 检测、分割、点云处理 | `Detection`、`Segmentation` |
| 传感器 | `sensor` | IMU、激光、里程计、点云的数据契约与拼装 | `ImuData`、`CollatorInterface` |
| 预测 | `prediction` | 动态障碍物轨迹预测 | `PredictionInterface`、`common/motion_model/` |
| 任务 | `task` | 导航、回充、巡检、探索等业务目标 | 任务状态机 |
| 系统 | `system` | 进程编排、日志、健康检查、OTA | 启动文件、监控 |
| 桥接 | `bridge` | gRPC 对外接口 | `*_service.proto` |
| 音频 | `audio` | 语音唤醒与播报 | 音频事件 |
| 公共 | `common` | 数学、日志、配置、时间 | 全仓库基础库 |
| 变换 | `transform` | TF 树与坐标查询 | `transform::Buffer`，见[坐标变换](../05_Framework/09_transform.md) |
| 载具 | `vehicle` | 底盘抽象与运动学模型 | 差速/阿克曼接口 |
| 工具 | `tools` | 数据集、评估、回放（Python 包） | 不进 CMake 构建图 |

卫星包与业务域平级，但独立演进：

| 包 | 作用 | 与核心的关系 |
|---|---|---|
| `automsgs` | protobuf 消息与 RPC 定义 | 被所有域依赖 |
| `autolink` | IPC 运行时与命令行 | 被所有域依赖 |
| `autoviz` | 可视化，替代 RViz | 订阅通道，不参与控制回路 |
| `autosim` | 多后端仿真（Habitat / Isaac / MuJoCo / Gazebo Sim / fake） | 生产与真机同构的数据 |
| `automanip` | 机械臂、四足、人形参考实现 | 复用消息与通信 |
| `autodriver` | 底盘、雷达、相机驱动 | 生产传感器数据 |
| `autoloop` | 数据闭环与录制 | 消费通道，产出数据集 |

## 关键概念

| 概念 | 一句话 | 谁负责 | 失效症状 |
|---|---|---|---|
| 域 | 编译与部署的最小单位，一个域一个开关 | 构建系统与进程编排 | 开关写错时域不参与构建，启动缺进程 |
| 通道 | 数据流的唯一入口，名字决定身份 | autolink | 类型写错不阻止绑定，读端解析失败 |
| 任务 | 业务语义，最终拆成规划请求 | task / navigator | 任务层缺失时只能手发底层 action |
| 坐标系 | `map → odom → base_link → sensor` 的跨域契约 | 定位、载具、驱动各管一段 | 任一段缺失，规划与控制同时失败 |

四者的关系看上一节的数据流图：任务经通道调用域，域之间只经通道交换数据，坐标系贯穿所有域。

## 系统位置

从部署视角看，一套完整系统分四层：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TB
  Cloud["云服务<br/>任务下发 · 地图管理 · 数据回流"]
  App["应用进程：task / navigator"]
  Core["核心进程：localization · map · planning · control · perception"]
  HW["硬件层：autodriver · autosim"]
  Cloud -->|gRPC| App
  App -->|channel| Core
  Core -->|channel| HW

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class App process
  class Core data
  class Cloud,HW external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

层与层之间只有两种接口：`channel` 传数据，gRPC 传命令。不存在第三种隐式耦合
（共享内存裸指针、全局单例、直接函数调用跨域）。

## 一条数据从传感器到轮子

把上面的分层展开成一次真实闭环，数据只沿一条链走，定位与任务两条支路在链上汇合：

![端到端数据流：数据面每拍从传感器到轮子，任务面按事件调用规划与控制；定位同时供给地图与规划](images/fig_overview_dataflow.png)

| 阶段 | 输入 | 输出 | 关键契约 |
|---|---|---|---|
| 感知 | 相机、激光、点云 | 检测框、分割、障碍点 | `/perception/onnx/*` |
| 定位 | 激光、IMU、里程计 | `map → odom` 变换、位姿 | `/odom`、`/tf` |
| 地图 | `/map`、障碍观测、位姿 | 全局与局部代价地图 | `/global_costmap`<br>`/local_costmap` |
| 规划 | 代价地图、起点、目标 | 全局路径 | `/plan` |
| 控制 | 路径、实测速度、局部代价 | 速度指令 | `/cmd_vel` |
| 执行 | 速度指令 | 轮速与里程计 | 底盘反馈 `/odom` |

读图看两个闭环：**控制环**（规划 → 控制 → 底盘 → `/odom` → 控制）决定每一拍怎么走；
**任务环**（`/navigate_to_pose` → 行为树 → 规划/控制 → 结果）决定这一趟去哪里、失败后怎么恢复。
定位是所有环的共同输入，`/tf` 断链时规划与控制会同时失效。

## 与 Nav2 的对照

概念对齐，实现不同。对齐是为了让熟悉 Nav2 的人能迁移，不同是为了量产。

| 维度 | Nav2 | autonomy | 差异原因 |
|---|---|---|---|
| 进程模型 | 每个节点一个进程，可组合 | 每个域一个进程，域内多线程 | 减少进程数，降低调度开销 |
| 通信 | DDS（Fast DDS / Cyclone） | autolink（INTRA / SHM / RTPS） | 跨机发现默认关闭（同机走事件文件），小消息延迟降低一个量级 |
| 消息 | ROS IDL，`.msg` | protobuf，`.proto` | 跨语言、向前兼容、gRPC 复用 |
| 行为树 | BehaviorTree.CPP | Navigator 行为树 + 插件 | 行为树可配置，节点可插拔 |
| 可视化 | RViz2 | autoviz | 纯 C++，无 Qt/ROS 依赖冲突 |
| 仿真 | Gazebo | Habitat / Isaac / MuJoCo / Gazebo Sim（另有 fake） | 场景、物理与已有资产按需选择 |
| 配置 | 参数 YAML，运行时可变 | 分层 YAML + proto 默认值 | 量产配置需可版本化、可审计 |

:::{note}
**差异不是优劣判断。** 需要 ROS 生态时，`autonomy` 的桥接层可以把通道暴露成 ROS 接口；
反过来不成立，这是选择自研运行时的代价，也是它的收益来源。
:::

## 版本与兼容

| 项 | 值 | 说明 |
|---|---|---|
| 版本 | 0.4.0 | 见仓库根 `version.json` |
| 语言标准 | C++20 | 使用 `concept`、`std::span`、`<format>` |
| 许可 | Apache-2.0 | 商用可用，需保留声明 |
| 平台 | Linux x86_64 / ARM64 | 同一套 CMake，无平台宏分支 |
| 最低 CMake | 3.22 | 使用 preset 与 `FILE_SET` |

## 小结

概览页只回答一个问题：这套系统用什么结构换取量产能力。答案是三条：域级裁剪控制体积、
自研通道控制延迟、protobuf 控制接口演化成本。

## 延伸阅读

- 想动手：[02 快速上手](02_quickstart.md)
- 想看分层细节：[03 架构与能力](03_system_architecture.md)
- 想看目录与开关：[04 仓库与生态](04_repository.md)
