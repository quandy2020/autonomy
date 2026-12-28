# 定位指南

定位输出机器人在世界里的位姿和朝向。下游规划与控制都吃这份输出。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看三个后端怎么选 | [定位概览](01_overview.md) |
| 跑通数据集或录包 | [定位快速开始](02_quickstart.md) |
| 查位姿漂、回环慢 | [定位数学原理](03_math.md) |
| 换场景、改 Lua、调外参 | [定位使用指南](04_usage.md) |
| 看三个后端怎么装配 | [定位架构](05_architecture.md) |
| 配激光惯性后端 | [Argus 激光–惯性 Voxel-SLAM](06_argus.md) |
| 配 2D / 3D 激光建图 | [Cartographer 激光 SLAM](07_cartographer/index.rst) |
| 看视觉后端限制 | [Atlas 多传感器 SLAM](08_atlas/index.rst) |
| 融合轮速与 IMU | [里程计融合（平面 EKF）](09_odometry_fusion.md) |
| 对照三个后端 | [定位综述](10_survey.md) |

不输出位姿是数据链问题。输出位姿但漂是算法与标定问题。位姿跳变通常是回环或定位重置。

## 三个后端

| 后端 | 输入 | 适用 |
|---|---|---|
| Cartographer | 2D/3D 激光，可选 IMU | 室内、需要 `.pbstream` |
| Atlas | 单目、双目、RGB-D | 纹理丰富、无激光 |
| Argus | 激光加 IMU | 剧烈运动、室外 |

选错后端，调参救不回来。长走廊是 Cartographer 的典型退化场景。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["定位概览"] --> B["定位快速开始"]
  B --> C["定位使用指南"]
  C --> D["定位架构"]
  D --> E["Cartographer / Atlas / Argus"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`map → odom` 由定位发布。`odom → base_link` 由载具发布。两者职责不能互换。

先跑通默认后端，再读原理。换后端时直接看对应专题页。
