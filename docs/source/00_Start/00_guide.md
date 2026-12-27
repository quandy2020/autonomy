# 系统介绍

autonomy 0.4.0 是一套面向移动机器人整机的 C++20 多进程软件栈：一个消息集、一个 IPC 运行时、
一组按职责切分的业务域，以及围绕它们的可视化、仿真与运维工具。许可 Apache-2.0，x86_64 与
ARM64 同一套 CMake，不写平台宏分支。

## 本章解决什么

新读者最常卡在三处：

1. **把它当成一个库。** 以为有 `libautonomy.so`，链上就能用。它是多进程机器人栈：规划、控制、
   任务、定位、桥接各跑各的进程，靠 `autolink` 通信。
2. **按 ROS 2 的习惯找 `topic`。** 这里的话题叫 `channel`，类型来自 `automsgs`，身份由名字决定。
   也没有 `ros2 topic list`，对应的是 `autolink channel list`。
3. **一上来读算法。** 跳过数据契约直接读 planner，满眼 `const&`，不知道谁生产、谁消费、
   坐标系是什么。

从 ROS 2 过来的人可以先做这张对照，再看后面的表：

| ROS 2 里 | 这里 | 差别 |
|---|---|---|
| 节点 | 域，一个域一个进程 `autonomy.<domain>` | 域内多线程，进程数更少 |
| topic | `channel`，名字决定身份 | 类型写错不阻止绑定，只在解析时报错 |
| DDS 发现 | `autolink`，同机走事件文件 | 跨机发现默认关闭，小消息延迟低一个量级 |
| `.msg` / IDL | `automsgs` 里的 `.proto` | 跨语言、向前兼容，gRPC 复用 |
| RViz2 | `autoviz` | 纯 C++ 绘制，订阅通道 |

## 域与卫星包

业务域位于 `autonomy/<domain>`，共十五个。每个域至少产出一个库 `autonomy_<domain>`；要独立运行
的域再加可执行文件 `autonomy.<domain>`，只出库的域（`map`、`sensor`、`prediction`）由别的进程加载。

![十五个目录与三种产物形态](images/fig_domains.png)

三种底色分别对应底座与坐标、行走与理解、业务与对外；卡片第三行是产物形态，标了「库 + 进程」
的域才会出现在 `build/<preset>/bin` 里。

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
| 变换 | `transform` | TF 树与坐标查询 | `transform::Buffer` |
| 载具 | `vehicle` | 底盘抽象与运动学模型 | 差速/阿克曼接口 |
| 工具 | `tools` | 数据集、评估、回放（Python 包） | 不进 CMake 构建图 |

`tools` 是唯一没有 `CMakeLists.txt` 的目录，所以它没有开关——14 个域各有一个开关，全部缺省 ON。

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

## 四个概念

读代码时的全部心智模型都在这四个词上，后面每一章只加细节：

| 概念 | 一句话 | 失效症状 |
|---|---|---|
| 域 | 编译与部署的最小单位，一域一开关，见[系统架构](02_architecture.md) | 开关写错时域不参与构建，启动缺进程 |
| 通道 | 数据流的唯一入口，名字决定身份，见[通信层架构](../04_autolink/01_architecture.md) | 类型写错不阻止绑定，读端解析失败 |
| 任务 | 业务语义，最终拆成规划请求，见[任务概览](../03_autonomy/task/01_overview.md) | 任务层缺失时只能手发底层 action |
| 坐标系 | `map → odom → base_link → sensor` 跨域契约，见[坐标变换](../03_autonomy/common/08_transform.md) | 任一段缺失，规划与控制同时失败 |

## 要会的五项

按重要性排序，缺哪项先补哪项：

| 知识 | 用在哪 | 最低要求 |
|---|---|---|
| C++20 | 全部源码 | 读懂模板、`std::optional`、结构化绑定、`concept` |
| CMake | 构建与裁剪 | 会写 `target_link_libraries`、看懂 `option()` |
| 机器人坐标与 TF | 定位、规划、控制 | 理解 `map → odom → base_link` 链式变换 |
| protobuf | 消息与接口 | 会读 `.proto`，知道 `repeated` 与 `oneof` |
| 概率与优化 | 定位、规划 | 高斯分布、最小二乘、梯度下降 |

不要求 ROS 经验。有 ROS 经验反而要先忘掉两件事：节点必须由 `rclcpp` 管理、话题必须走 DDS 发现。
这里两者都不成立。

## 阅读顺序

下图是推荐路径，箭头是「读完之后」的关系，不是依赖关系。

![三条阅读路线共用一张十三章的地图](images/fig_reading_path.svg)

十三章分成地基、能力、支撑三段，最后一章按症状查；每条路线只走其中几站，右侧四页不属于任何
单一阶段，随时可以插读。

三条典型路线，括号里是预计时间：

- **A 先跑起来（半天）**：[快速指南](01_quickstart.md) → [安装构建](../01_Build/00_guide.md)
  → [运行部署](../02_Run/00_guide.md) → [看数据](../08_autoviz/02_quickstart.md)
- **B 改算法（两天）**：[系统架构](02_architecture.md) → [规划](../03_autonomy/planning/00_guide.md)
  → [控制](../03_autonomy/control/00_guide.md)
- **C 接业务（一天）**：[系统架构](02_architecture.md)
  → [导航编排](../03_autonomy/task/navigator/00_guide.md) → [导航任务](../03_autonomy/task/00_guide.md)
  → [桥接](../03_autonomy/bridge/04_grpc.md)

:::{note}
**固定数字的口径统一写在术语表。** 文中出现的固定数字（14 个业务域、8 个可编包、24 个消息分组、
74 个 RPC 等）见[术语表](../Meta/03_glossary.md)。若某页数字与它不一致，以术语表为准。
:::
