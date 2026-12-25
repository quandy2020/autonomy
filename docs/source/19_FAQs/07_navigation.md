# 导航问题

导航是四段串联：定位出位姿、规划出路径、控制出速度、任务管生命周期。排查按「哪一段的出口没有
东西」来定，而不是按报错文案猜。

![四段链路与各自可测的出口](images/fig_nav_faq_segments.png)

每张卡下面是这一段的出口通道与判断方法。链条是单向的：01 没有 `/tf`，02 必然没有 `/plan`；
02 没有路径，03 的速度就一定是零。所以从最左边开始查。

## 定位段

| 现象 | 先看 | 判据 |
|---|---|---|
| 没有位姿 | `autolink channel hz /tf` | 没有 `map→odom` 就是定位没起来 |
| 位姿抖动 | `echo` 里的时间戳与 `frame_id` | 时间戳用处理时刻、frame 写错都会抖 |
| 位姿漂移 | 长走廊、空旷场地 | 环境退化，调参只能缓解 |
| 位姿跳变 | 重定位触发 | 看是否刚发生过 `SetInitialPose` |

第三条要认清是环境问题：走廊里纵向没有特征，任何激光或视觉后端都会漂。换后端或加约束，
调参改不了本质。

## 规划段

| 现象 | 先看 | 判据 |
|---|---|---|
| 没有路径 | `autolink channel hz /plan` | 频率为 0 说明规划器没出结果 |
| 目标被判不可达 | 全局代价地图 | 目标落在 `254` 或地图外 |
| 路径穿墙 | 障碍层 `clearing` | 为 false 时旧障碍清不掉，墙会「长」出来 |
| 路径绕远 | `unknown` 的处理方式 | `allow_unknown=false` 时未知区按禁行算 |

第二条与第四条都被低估：`NavFn` 里 `setCostmap` 把未知格映射成 `253`（可通行但几乎最贵）或
`254`（禁行），取决于 `allow_unknown`。同一个 `unknown` 值两种走法完全不同，这是「规划绕远」
最常见的原因。

## 控制段

| 现象 | 先看 | 判据 |
|---|---|---|
| 有路径但不走 | `autolink channel echo /cmd_vel --once` | 全零说明控制器没收到路径或未激活 |
| 莫名倒车 | `vx_min` 是否为负 | 配 0 即禁止倒车，负值放开一小段倒车 |
| 跟随超调 | 路径曲率与 `vx_max` | 曲率大而限速高，必然切内弯 |
| 抖动 | 路径尖角 | 开平滑器，或调 `cost_scaling_factor` |

第一条要分清「控制器没发」与「发了但底盘没执行」：前者 `/cmd_vel` 全零，后者 `/cmd_vel` 有值
而机器人不动——后者去查驱动。

## 任务段

| 现象 | 看什么 | 注意 |
|---|---|---|
| 任务不启动 | `RequestActivation` 的返回 | 失败只留一条 `AWARN`，不排队 |
| 收到「忙」 | 槽被谁占着 | `ARRIVED` 之后槽位仍持有 |
| 到点不停 | 检查器配置 | `PositionGoalChecker` 只判位置不判朝向 |
| 状态对不上 | 流上的 `state` | `GetStatus` 只报 `RUNNING` / `IDLE` |

最后一行是这一页最该记住的：想区分「暂停了」还是「到了」还是「失败了」，只能读流上的终止帧。
`GetStatus` 回答的是「还在不在跑」，不是「跑到哪一步」。

## 排查顺序

按信号从上游到下游逐项检查，第一个断点就是问题所在：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1{{"/tf 有 map→odom？"}} -->|没有| R1["查定位与驱动"]
  Q1 -->|有| Q2{{"/plan 有输出？"}}
  Q2 -->|没有| R2["查目标与代价地图"]
  Q2 -->|有| Q3{{"/cmd_vel 非零？"}}
  Q3 -->|没有| R3["查控制器激活与检查器"]
  Q3 -->|有| Q4{{"机器人动了吗？"}}
  Q4 -->|没动| R4["查底盘驱动与使能"]
  Q4 -->|动了| OK["链路正常"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class R3,OK process
  class R2 data
  class Q1,Q2,Q3,Q4 decision
  class R1,R4 external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

四步里每步只问一个问题，答案要么是「有」要么是「没有」，不给模糊空间。

## 一次只改一处

调参最常见的错误是同时改膨胀半径与控制器增益，然后看结果变好了却不知道为什么。每轮只动一个
变量，记下改动前后的 `/plan` 与 `/cmd_vel`，才能归因。

## 失效条件

| 条件 | 现象 |
|---|---|
| 跳过 `/tf` 直接查规划 | 把「没有位姿」误判成「规划失败」 |
| `allow_unknown` 与预期不符 | 路径绕远或直接无解 |
| 用 `GetStatus` 判断暂停或到达 | 永远只看到 `RUNNING` / `IDLE` |
| 同时改两个参数 | 结果变好但无法归因 |

## 小结

导航故障按「定位 → 规划 → 控制 → 任务」四段定位，每段一条通道作为判据。链条单向，从最左边查起。
任务段的 `GetStatus` 只有两态，暂停与到达必须从流里读。

## 延伸阅读

- 单点导航树：[单点导航树](../16_Navigator/04_navigate_to_pose.md)
- 执行模式与互斥：[执行模式](../17_Tasks/06_execution_modes.md)
- 代价地图：[代价地图](../07_Map/03_costmap2d.md)

章末向下：[参考页指南](../20_Other/00_guide.md)。
