# 规划指南

规划解决「从当前位姿到目标，走哪条路」。它位于定位与控制的中间：输入位姿与代价地图，
输出一条路径；控制再把路径变成速度。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 该用哪个规划器 | 本章「五个规划器」与「选型判断」两节 |
| 有目标但规划失败 | [规划架构](01_architecture.md) 的失败落点表 |
| 想对比路径形态与复杂度 | [规划器总览](02_planner_algorithms.md) |
| 通道路径拐点太多 | [Theta* 规划器](05_theta_star.md) |
| 需要最短路的基准 | [Dijkstra 规划器](04_dijkstra.md) |
| 默认参数与势场行为 | [NavFn 规划器](03_navfn.md) |
| 未知环境里一路探索一路规划 | [FAR：增量可见性图规划器](06_far_planner.md) |
| 未知环境里怎么决定下一步看哪 | [TARE 探索规划](07_tare_exploration.md) |
| 田地或园区怎样铺满作业 | [覆盖作业规划（Fields2Cover）](08_coverage_fields2cover.md) |
| 五个规划器对应哪条技术线 | [规划综述](09_survey.md)（本章末尾，读完上面几页再看） |

规划失败九成不在算法：起点在障碍里、目标不可达、代价地图没更新、`default_planner_id` 与入口
不匹配。这四条都写在架构页，先排完再动参数。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["规划架构"] --> B["规划器总览"]
  B --> C["具体规划器：NavFn / Dijkstra / Theta*"]
  C --> D["FAR"]
  D --> E["TARE：探索用，路线归 FAR"]
  B --> F["覆盖作业规划：Fields2Cover<br/>不走插件"]
  F --> G["规划综述"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E,F,G data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先看架构页理清「谁调插件、失败落在哪一步」，再用总览页选型，最后才进具体算法的参数。
两个探索规划器有先后依赖：TARE 只看「该去哪」，路线由 FAR 算，所以先读 FAR 再读 TARE。

## 五个规划器

| 规划器 | 方法 | 适用 |
|---|---|---|
| NavFn | 栅格上的势场搜索，可选 A* | 通用室内、默认 |
| Dijkstra | 栅格上的均匀代价搜索 | 需要最短路保证 |
| Theta* | 允许任意角度的视线连接 | 通道宽敞、希望少拐点 |
| FAR | 增量可见性图 | 探索、大范围未知环境 |
| TARE | 探索路径规划，复用 FAR 的可见性图 | 未知区域里带路径优化的探索 |

前三个是通用路径规划，后两个面向探索。默认用 NavFn。

`planner_server.cpp` 的 `PlannerClassAliases()` 只注册这五个类（九个 id，含 `vista_planner` 等别名）。
`Fields2Cover` **不在**规划插件里——它是覆盖任务 `task/navigation/coverage` 直接调用的库，
所以传 `planner_id: "fields2cover"` 会找不到类。它另有一页：[覆盖作业规划（Fields2Cover）](08_coverage_fields2cover.md)。

## 选型判断

按路径形态与场景逐项判断：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1{"需要最短路径保证？"} -->|是| A1["Dijkstra"]
  Q1 -->|否| Q2{"希望路径光滑少拐点？"}
  Q2 -->|是| A2["Theta*"]
  Q2 -->|否| Q3{"未知环境探索？"}
  Q3 -->|是| A3["FAR（需路径优化则 TARE）"]
  Q3 -->|否| A4["NavFn（默认）"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A1,A2,A3,A4 data
  class Q1,Q2,Q3 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 规划的输入与输出

| 项 | 内容 | 缺失后果 |
|---|---|---|
| 起点 | 当前位姿 | 无法规划 |
| 终点 | 目标位姿 | 无法规划 |
| 代价地图 | 分层代价快照 | 路径穿墙 |
| 容忍度 | 终点附近的可接受范围 | 目标不可达时反复失败 |

代价地图用快照而不是长期持锁：规划可能耗时数十毫秒，持锁会阻塞更新。

## 输出语义

| 输出 | 含义 | 不含 |
|---|---|---|
| 路径 | 离散位姿序列 | 速度与时间 |
| 平滑后路径 | 连续曲率 | 动力学可行性 |
| 简化后路径 | 稀疏点 | 局部避障能力 |

路径不含时间信息，因此控制需要自己生成带时间的轨迹。这是规划与控制的分界。

## 与 Nav2 的关系

概念对齐、实现自研：规划器接口、代价地图语义、参数命名都对得上，但进程模型与配置格式
不同。熟悉 Nav2 的读者可以按参数名迁移，不必重学概念。

## 常见误区

**误区一：以为规划失败就是算法不好。**
多数失败是代价地图不健康或目标在障碍内，与算法无关。

**误区二：以为路径越平滑越好。**
过度平滑会把路径推到障碍附近。平滑的目标是曲率连续，不是最短。

**误区三：以为规划频率越高越好。**
全局规划通常只在目标变化或明显偏离时触发。周期重规划会浪费算力且引入抖动。

**误区四：以为允许未知区域总是安全。**
允许穿越未知区域会让路径进入未观测空间。室内导航应默认禁止。

## 自检清单

- [ ] 能说出五个规划器各自适用场景
- [ ] 知道规划输出不含速度与时间
- [ ] 知道代价地图用快照的原因
- [ ] 能区分「规划失败」与「控制跟不上」
- [ ] 知道允许未知区域的风险

## 小结

规划的主线是「选算法、给代价、拿路径」。默认 NavFn；需要最短路用 Dijkstra，需要少拐点
用 Theta*，覆盖作业与探索各有专用规划器。

## 延伸阅读

- 数据流：[架构](01_architecture.md)
- 算法对照：[规划器总览](02_planner_algorithms.md)
- 实现细节： [NavFn、Dijkstra、Theta*](02_planner_algorithms.md)
- 下一章：[Control 运动控制](../09_Control/00_guide.md)
