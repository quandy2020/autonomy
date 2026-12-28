# 规划指南

规划从当前位姿到目标搜一条路径。输入是位姿与代价地图，输出是路径。速度由控制生成。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看谁调插件、失败落在哪一步 | [规划架构](01_architecture.md) |
| 对比路径形态与复杂度 | [规划器总览](02_planner_algorithms.md) |
| 用默认规划器 | [NavFn 规划器](03_navfn.md) |
| 要最短路基准 | [Dijkstra 规划器](04_dijkstra.md) |
| 通道宽、希望少拐点 | [Theta* 规划器](05_theta_star.md) |
| 未知环境里规划 | [FAR：增量可见性图规划器](06_far_planner.md) |
| 决定下一步看哪 | [TARE 探索规划](07_tare_exploration.md) |
| 田地或园区铺满作业 | [覆盖作业规划（Fields2Cover）](08_coverage_fields2cover.md) |
| 对照技术线 | [规划综述](09_survey.md) |

规划失败九成不在算法：起点在障碍里、目标不可达、代价地图没更新、`default_planner_id` 与入口不匹配。

## 五个规划器

| 规划器 | 方法 | 适用 |
|---|---|---|
| NavFn | 栅格势场，可选 A* | 通用室内，默认 |
| Dijkstra | 均匀代价搜索 | 需要最短路保证 |
| Theta* | 任意角度视线连接 | 通道宽敞 |
| FAR | 增量可见性图 | 探索 |
| TARE | 探索路径，复用 FAR | 未知区域探索 |

`Fields2Cover` 不在规划插件里。传 `planner_id: "fields2cover"` 会找不到类。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["规划架构"] --> B["规划器总览"]
  B --> C["NavFn / Dijkstra / Theta*"]
  C --> D["FAR"]
  D --> E["TARE 探索规划"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

TARE 只看该去哪，路线由 FAR 算。先读 FAR 再读 TARE。路径不含时间，控制自己生成带时间的轨迹。
