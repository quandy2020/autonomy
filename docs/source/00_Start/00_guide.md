# 入门指南

autonomy 是移动机器人整机栈：接收目标，估计位姿，规划路径，输出速度。各域跑独立进程，靠 `autolink` 通道交换数据。许可 Apache-2.0。

## 本章解决什么

| 你要弄清的事 | 读哪一页 |
|---|---|
| 这套系统做什么、不做什么 | 本页 |
| 分层、进程、一次导航怎么走 | [系统架构](02_architecture.md) |
| 域、通道、位姿这些名字指什么 | [术语](01_glossary.md) |
| 在 SpaceHero 里编译 | [安装构建指南](../01_Build/00_guide.md) |
| 拉起进程并确认健康 | [运行部署指南](../02_Run/00_guide.md) |

## 系统做什么

输入是传感器数据、地图和任务目标。输出是底盘速度 `/cmd_vel`，以及对外的 gRPC 状态。中间经过定位、地图、规划、控制、任务编排。

| 输入 | 处理 | 输出 |
|---|---|---|
| 激光、IMU、里程计 | `localization` 估计位姿 | `map → odom` |
| 地图与障碍 | `map` 维护代价地图 | 通行成本 |
| 目标点 | `task` 拆成导航请求 | 一次导航 |
| 位姿与代价地图 | `planning` 求路径 | `/plan` |
| 路径 | `control` 跟踪 | `/cmd_vel` |
| 外部调用 | `bridge` 提供 gRPC | 任务状态 |

`autonomy/` 下有 15 个目录。其中 14 个域各有一个开关，缺省全开。`tools` 是 Python 包，不进 CMake。

卫星包与业务域平级：`automsgs` 定义消息，`autolink` 负责通信，`autodriver` 接硬件，`autosim` 做仿真，`autoviz` 做可视化，`automanip` 做操作，`autoloop` 做录制。

本栈不替代底盘固件，也不把算法写进单一进程。换规划器改插件与配置，不改通道名字。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["术语"] --> B["系统架构"]
  B --> C["安装构建指南"]
  C --> D["运行部署指南"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C process
  class D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先读[术语](01_glossary.md)，再读[系统架构](02_architecture.md)。编译走[安装构建指南](../01_Build/00_guide.md)，运行走[运行部署指南](../02_Run/00_guide.md)。完整名词与数字口径见[术语表](../Meta/03_glossary.md)。

下一章：[安装构建指南](../01_Build/00_guide.md)。
