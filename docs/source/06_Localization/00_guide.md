# 定位指南

定位回答一个问题：**机器人在世界里的哪一位、朝哪个方向。** 它同时是规划的前提与控制的
输入，一旦出错，下游全部失效，而且失败方式往往不是报错，而是「路径算出来但走不到」。

本章按「先选后端、再看原理、最后调参」组织。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 该用激光、视觉还是激光惯性 | 本章「三个后端」与「选型判断」两节 |
| 位姿漂、回环慢、到点前抖动 | [数学原理](03_math.md) |
| 想跑通一个数据集或一段录包 | [快速开始](02_quickstart.md) |
| 换场景、改 Lua、调外参与时间同步 | [使用指南](04_usage.md) |
| 想知道三个后端在进程里怎么装配 | [定位架构](05_architecture.md) |
| 轮速与 IMU 怎么融合成里程计 | [里程计融合（平面 EKF）](09_odometry_fusion.md) |
| 激光惯性后端的具体配置 | [Argus 激光–惯性 Voxel-SLAM](06_argus.md) |
| 2D / 3D 激光后端的建图与会话 | [Cartographer](07_cartographer/index.rst) |
| 视觉后端还剩哪些限制 | [Atlas](08_atlas/index.rst) |
| 三个后端的横向对照与演进 | [定位综述](10_survey.md) |

三类失败要分开看：**不输出位姿**是数据链问题（话题、外参、时间同步）；**输出位姿但漂**是算法与
标定问题；**位姿跳变**通常是回环或定位重置。把三者混在一起调参，通常会把好的一段也调坏。

## 三个后端

| 后端 | 输入 | 输出 | 适用 |
|---|---|---|---|
| Cartographer | 2D/3D 激光，可选 IMU | 栅格地图与位姿 | 室内、结构化环境、需要 `.pbstream` |
| Atlas | 单目、双目、RGB-D，可选 IMU | 稀疏地图与位姿 | 纹理丰富、无激光或激光退化 |
| Argus | 激光加 IMU | 体素地图与位姿 | 剧烈运动、室外、激光为主 |

三者的差别不在精度高低，而在**传感器依赖**与**环境假设**。选错后端，调参救不回来。

## 选型判断

先看有没有激光，再看是否要栅格地图与是否需要抗剧烈运动：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1{"有激光？"} -->|否| A1["Atlas：相机为主"]
  Q1 -->|是| Q2{"需要栅格地图给规划用？"}
  Q2 -->|是| A2["Cartographer"]
  Q2 -->|否| Q3{"运动剧烈 / 室外 / 长走廊？"}
  Q3 -->|是| A3["Argus"]
  Q3 -->|否| A4["Cartographer（默认）"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A1 entry
  class A2,A3,A4 data
  class Q1,Q2,Q3 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

长走廊是 Cartographer 的典型退化场景：几何约束几乎共线，扫描匹配无法约束沿走廊方向的
位移。此时要么加 IMU，要么换 Argus。

## 输出与契约

定位对外的契约只有两项，其余都是内部实现：

| 输出 | 形式 | 消费方 |
|---|---|---|
| `map → odom` 变换 | 变换树 | 规划、控制、可视化 |
| 位姿与轨迹 | 通道消息 | 规划、任务、录制 |

注意 `map → odom` 由定位发布，`odom → base_link` 由载具发布。定位不发布后者，两者职责
不能互换。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["概览"] --> B["快速开始"]
  B --> C["使用指南"]
  C --> D["数学原理"]
  C --> E["架构"]
  D --> E
  E --> F["Cartographer"]
  E --> G["Atlas"]
  E --> H["Argus"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C,D,E process
  class F,G,H data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先跑通默认后端，再读原理；换后端时直接看对应专题页。

## 常见误区

**误区一：以为定位只是「算个位置」。**
它同时维护地图、坐标系变换、以及时间对齐。三者任一不稳，位姿就不可信。

**误区二：以为换个后端就能解决漂移。**
漂移通常来自传感器标定或时间同步。换后端只是换了一套对误差更敏感或更不敏感的实现。

**误区三：以为 `map → odom` 越频繁越好。**
该变换的更新频率应与定位解算频率一致。每帧都写会让下游看到位姿抖动，而不是更准。

**误区四：以为纯定位不需要建图。**
纯定位模式要求已有地图文件（`.pbstream`）。没有地图时会退化为建图，行为完全不同。

## 自检清单

- [ ] 能说出三个后端各自的传感器依赖
- [ ] 知道定位发布哪一段变换，载具发布哪一段
- [ ] 能启动默认后端并看到位姿
- [ ] 知道纯定位与建图的区别，以及需要什么文件
- [ ] 知道位姿抖动与漂移的不同处理方向

## 小结

定位这一章的主线是「选后端、看原理、调参数」。判断选型只看两条：有什么传感器、环境有
什么几何退化。

## 延伸阅读

- 能力与边界：[概览](01_overview.md)
- 十分钟跑通：[快速开始](02_quickstart.md)
- 原理与假设：[数学原理](03_math.md)
- 下一章：[Map 地图模块](../07_Map/00_guide.md)
