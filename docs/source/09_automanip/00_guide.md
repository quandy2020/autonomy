# Automanip 指南

`automanip` 是机械臂的规划与执行栈，按 MoveIt 同构组织：模型、约束、规划、分发四层，外加一个
独立的最优控制子库 `bolza`。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 规划栈怎么分层、主进程起哪些部件 | [机械臂操作栈](01_manipulation.md) |
| 想用 MPC 或轨迹优化，选哪个求解器 | [Bolza 最优控制子库](02_bolza.md) |
| 怎么编、怎么跑 cartpole 这类示例 | [构建、示例与排障](03_ops.md) |
| 机械臂与视觉怎么闭环 | [机械臂操作栈](01_manipulation.md) 的「闭环演示」一节 |
| 求解器不收敛怎么调 | [Bolza 最优控制子库](02_bolza.md) 的「失败模式」一节 |
| 想看端到端抓取演示怎么跑 | [MuJoCo 抓取演示](04_mujoco_demo.md) |
| 装库、写一个问题、跑 demo | [Bolza 上手与配置](05_bolza_usage.md) |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["机械臂操作栈"] --> B{"要不要最优控制"}
  B -->|要| C["Bolza 求解器"]
  B -->|不要| D["直接用规划栈"]
  C --> E["构建、示例与排障"]
  D --> E

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  class A entry
  class B decision
  class C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

只做抓取与到点运动，读完第一页就够了；要在线滚动优化或给控制加约束，再进 `bolza`。

## 三页读完能做什么

1. 说出一次规划请求经过哪几层，出问题时该看哪一层的日志。
2. 在 11 个求解器里按「约束软硬 + 是否在线」两步选出起点。
3. 用示例在没有真机的机器上跑出代价收敛曲线。

判断标准：给你一个「规划返回空轨迹」，能立刻说出两个最常见原因，而不是先去改参数。

## 与其他章的关系

| 相邻章 | 边界 |
|---|---|
| [03_autonomy/control](../03_autonomy/control/00_guide.md) | 那里是移动底盘的控制律，机械臂整栈在这里 |
| [08_autoviz](../08_autoviz/00_guide.md) | 3D 视图里看轨迹，模型本身的组织归本章 |
| [07_autosim](../07_autosim/00_guide.md) | 物理仿真归它，`bolza` 的示例不依赖仿真 |

机械臂与视觉的耦合点只有一处：目标位姿由感知给，规划器只负责可达性与避碰。
