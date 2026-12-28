# 入门指南

autonomy 0.4.0 是面向移动机器人整机的 C++20 多进程软件栈。规划、控制、任务、定位、桥接各跑独立进程，靠 `autolink` 通信。许可 Apache-2.0。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 从零编译并看到位姿 | [快速上手](01_quickstart.md) |
| 一次导航经过哪些进程和通道 | [系统架构](02_architecture.md) |
| 在 SpaceHero 里 colcon 编译 | [安装构建指南](../01_Build/00_guide.md) |
| 拉起进程并确认健康 | [运行部署指南](../02_Run/00_guide.md) |

先跑通最小闭环，再读算法。跳过通道与坐标系直接读 planner，无法判断数据从哪来。

## 系统组成

业务域位于 `autonomy/<domain>`。每个域至少产出库 `autonomy_<domain>`；独立运行的域再加可执行文件 `autonomy.<domain>`。`map`、`sensor`、`prediction` 只出库，由别的进程加载。

![十五个目录与三种产物形态](images/fig_domains.png)

卡片第三行标了「库 + 进程」的域，才会出现在 `build/<preset>/bin`。

| 域 | 职责 | 关键接口 |
|---|---|---|
| `localization` | 激光/视觉 SLAM，输出位姿 | `map → odom`、`Odometry` |
| `map` | 栅格、代价地图、ESDF | `Costmap2D`、`GridMap` |
| `planning` | 全局与局部规划 | `Plan`、`Trajectory` |
| `control` | 路径跟随，输出速度 | `/cmd_vel` |
| `perception` | 检测、分割、点云 | `Detection` |
| `sensor` | IMU、激光、里程计契约 | `ImuData` |
| `prediction` | 动态障碍轨迹 | `PredictionInterface` |
| `task` | 导航、回充、巡检、探索 | 任务状态机 |
| `system` | 编排、日志、健康检查、OTA | 启动文件 |
| `bridge` | 对外 gRPC | `*_service.proto` |
| `audio` | 语音唤醒与播报 | 音频事件 |
| `common` | 数学、日志、配置、时间 | 全仓库基础库 |
| `transform` | TF 树与坐标查询 | `transform::Buffer` |
| `vehicle` | 底盘抽象与运动学 | 差速/阿克曼接口 |
| `tools` | 数据集、评估、回放 | Python 包，不进 CMake |

`tools` 没有 `CMakeLists.txt`。其余 14 个域各有一个开关，全部缺省 ON。

卫星包与业务域平级：

| 包 | 作用 |
|---|---|
| `automsgs` | protobuf 消息与 RPC 定义 |
| `autolink` | IPC 运行时与命令行 |
| `autoviz` | 可视化，订阅通道 |
| `autosim` | 多后端仿真 |
| `automanip` | 机械臂、四足、人形参考实现 |
| `autodriver` | 底盘、雷达、相机驱动 |
| `autoloop` | 数据闭环与录制 |

## 四个概念

| 概念 | 含义 | 失效表现 |
|---|---|---|
| 域 | 编译与部署的最小单位 | 开关写错，启动缺进程 |
| 通道 | 名字决定身份的数据入口 | 类型写错，读端解析失败 |
| 任务 | 业务语义，最终拆成规划请求 | 只能手发底层 action |
| 坐标系 | `map → odom → base_link → sensor` | 规划与控制同时失败 |

从 ROS 2 过来时，对应关系是：节点 → 域进程，`topic` → `channel`，`ros2 topic list` → `autolink channel list`。

## 阅读顺序

![三条阅读路线共用一张十三章的地图](images/fig_reading_path.svg)

- **先跑起来**：[快速上手](01_quickstart.md) → [安装构建指南](../01_Build/00_guide.md) → [运行部署指南](../02_Run/00_guide.md)
- **改算法**：[系统架构](02_architecture.md) → [规划指南](../03_autonomy/planning/00_guide.md) → [控制指南](../03_autonomy/control/00_guide.md)
- **接业务**：[系统架构](02_architecture.md) → [导航任务指南](../03_autonomy/task/00_guide.md) → [gRPC 服务端](../03_autonomy/bridge/04_grpc.md)

下一章：[安装构建指南](../01_Build/00_guide.md)。

:::{note}
**固定数字以术语表为准。** 14 个业务域、8 个可编包、24 个消息分组、74 个 RPC 见[术语表](../Meta/03_glossary.md)。
:::
