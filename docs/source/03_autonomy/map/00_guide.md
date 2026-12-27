# 地图指南

地图是所有上层算法的公共前提：规划在上面搜路径，控制在上面判安全，任务在上面判到达。
本页解释地图为什么有多种表示，以及什么时候用哪一种。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 该用哪一种地图表示 | 本章「三类表示」与「选型判断」 |
| 规划穿墙、贴墙、绕远 | [地图架构](01_architecture.md) 的层顺序 |
| 地图里有哪些组件、谁更新谁 | [地图组件总览](02_map_components.md) |
| 代价怎么从障碍传播出来、到底该配哪些参数 | [地图组件总览](02_map_components.md)的「原理」与「参数」两节 |
| 代价 0–255 怎么读、膨胀怎么配 | [代价地图](03_costmap2d.md) |
| 点云障碍没进代价地图、悬空物挡路 | [代价地图](03_costmap2d.md) 的体素层 |
| 只想看数据结构的定义 | [多层栅格地图](04_grid_map.md) |
| 距离与梯度从哪来 | [ESDF 距离场](05_esdf.md) |
| 要判断四种表示的量纲差异 | [地图表示综述](06_survey.md) |

四种表示的量纲不同：代价是 0–255 的无量纲值，ESDF 是米，2.5D 是每格一个任意标量，语义层是
标签。混用最典型的后果是把代价当距离插值，或把 ESDF 的 10000（未更新）当真值。

## 四种表示

| 表示 | 数据结构与量纲 | 主要消费者 | 典型问题 |
|---|---|---|---|
| 占据栅格 | 二维 `int8`：`-1` / `0–100` | 全局规划 | 分辨率与内存 |
| 代价地图 | 多层二维 `0–255`，无量纲 | 局部规划、控制 | 层顺序与膨胀 |
| 多层高程栅格 | 每格一个浮点标量（米或任意单位） | 越野、坡道、控制器评分 | 数据对齐 |
| ESDF | 每格到最近障碍的距离，**米** | 需要距离场的规划与评分 | 未更新格是哨兵值，不是真距离 |

四者不是替代关系：占据栅格描述「哪里是墙」，代价地图描述「走这里有多贵」，多层栅格描述
「地面起伏怎样」，ESDF 直接给出「离障碍多远」。量纲不同是它们最容易混用的一处——把代价当距离、
或把 ESDF 的哨兵值当真距离，都不会报错。

## 为什么不能只用一张图

| 需求 | 单张占据栅格能否满足 | 原因 |
|---|---|---|
| 全局最短路径 | 能 | 结构与障碍足够 |
| 贴边安全通行 | 不能 | 需要膨胀与分层代价 |
| 坡道与台阶 | 不能 | 缺少高度维度 |
| 语义区域限速 | 不能 | 缺少语义层 |

每种新需求都会引入一层新数据，而不是改原图。这也是代价地图采用「层」结构的原因。

## 选型判断

先看是否只在平地跑，再看是否需要高程与语义：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  S(["选地图表示"]) --> Q1(["只在平地跑？"])
  Q1 -->|是| A["占据栅格 + 代价地图"]
  Q1 -->|否| Q2(["有坡道与起伏？"])
  Q2 -->|是| B["多层高程栅格"]
  Q2 -->|否| A
  A --> Q3(["需要语义与区域规则？"])
  B --> Q3
  Q3 -->|是| C["叠加语义层"]
  Q3 -->|否| E["保持现有层"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B process
  class S,A,C,E data
  class Q1,Q2,Q3 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

三条可以叠加：平地场景也常需要语义层（例如禁行区），只是不必引入高程。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["架构"] --> B["组件总览"] --> C["代价地图"] --> D["多层栅格"] --> E["综述"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先看架构理解数据流，再看组件总览决定用哪种，最后按需深入两种实现。
