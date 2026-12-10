# 规划器总览

五个全局规划器插件分成三类：栅格搜索、任意角度搜索、专用任务规划。本页给出插件 id、
别名、复杂度与默认值，用于选型。

![五个插件、别名与四处默认值](images/fig_planner_plugins.png)

五张卡片是 `planner_server.cpp` 里注册的五个类，卡片第二行是能直接写进配置的 id。同一个
类可以有多个 id（例如 `far_planner` 与 `vista_planner` 都指向 `FarPlanner`），别名在
`PlannerClassAliases()` 里归一后再查表。

下方那张表最容易踩：默认规划器不是全局唯一的，而是每个入口各写一份。单起规划服务是
`navfn_planner`，导航任务与自动探索都是 `far_planner`。

## 三类对比

| 类别 | 规划器 | 搜索空间 | 保证 |
|---|---|---|---|
| 栅格搜索 | NavFn、Dijkstra | 八连通栅格 | 最优（在栅格意义上） |
| 任意角度 | Theta* | 栅格加视线连接 | 次优，但路径更短更直 |
| 专用任务 | FAR、Fields2Cover | 可视性或区域几何 | 依任务定义 |

「栅格意义上的最优」不等于真实最短：八连通路径只能走 45 度倍数方向，实际长度比连续最
短路长。

## 复杂度

| 规划器 | 时间复杂度 | 内存 | 说明 |
|---|---|---|---|
| Dijkstra | $O(N \log N)$ | 与格数成正比 | $N$ 为可通行格数 |
| NavFn | 同上，可选启发式加速 | 同上 | 加 A* 后平均更快 |
| Theta* | 高于 Dijkstra | 同上 | 每次扩展需视线检测 |
| FAR | 与可见性图规模相关 | 增量维护 | 适合大范围 |

视线检测是 Theta* 的主要开销：每次候选连接都要沿直线采样判障。

## 参数对照

三个插件的配置字段并不对称，下表按 `proto/*_planner.proto` 的原文列：

| 字段 | NavFn | Dijkstra | Theta* | 含义 |
|---|---|---|---|---|
| `tolerance` | 有 | 有 | 无 | 离目标多近算到达（米） |
| `allow_unknown` | 有 | 有 | 有 | 是否允许穿过未知栅格 |
| `use_final_approach_orientation` | 有 | 有 | 无 | 末段是否对齐终点朝向 |
| `use_astar` | 有 | 无 | 无 | 是否加启发式（缺省 false，即纯 Dijkstra 扩张） |
| `how_many_corners` | 无 | 无 | 有 | 邻域取 4 或 8，缺省 8 |
| `w_euc_cost` / `w_traversal_cost` / `w_heuristic_cost` | 无 | 无 | 有 | 欧氏、通行代价、启发式三者的权重 |
| `terminal_checking_interval` | 无 | 无 | 有 | 每隔多少次扩展检查一次取消，缺省 5000 |

两处最常调：NavFn 的 `tolerance` 决定「离目标多近算到达」，过大停在远处、过小在障碍附近
反复失败；Theta* 的 `how_many_corners` 从 8 降到 4，每步只扩展四个方向，路径也随之只能
走直角。
## 路径形态

| 规划器 | 拐点数量 | 曲率连续性 | 适合 |
|---|---|---|---|
| Dijkstra | 多 | 差 | 兜底与对比基准 |
| NavFn | 多 | 差 | 通用 |
| Theta* | 少 | 较好 | 宽敞环境 |

拐点少不等于可执行：控制需要曲率连续，因此无论用哪个规划器，都建议开启平滑。

## 选择依据

| 需求 | 选择 | 理由 |
|---|---|---|
| 通用导航 | NavFn | 成熟、参数齐全 |
| 需要基准对比 | Dijkstra | 语义最清晰 |
| 通道宽敞、希望少拐点 | Theta* | 视线连接减少折线 |
| 未知区域探索 | FAR | 增量维护可见性 |
| 未知区域探索（带路径优化） | TARE | 点对点与 GetPlan 复用 FAR 的可见性图 |
| 农田或清扫覆盖 | Fields2Cover | 覆盖而非点到点 |

## 共同约束

| 约束 | 说明 |
|---|---|
| 地图必须健康 | 膨胀合理、障碍及时 |
| 目标必须在可通行区域 | 否则任何算法都失败 |
| 起点必须是当前位姿 | 用旧位姿会得到不可执行的路径 |

三条与算法无关，却是规划失败的主要原因。排查顺序应当从这三条开始。

## TARE 的边界

TARE 在这套栈里不是一个独立自足的规划器，理解它要分清三件事：

| 内容 | 在哪 |
|---|---|
| 插件 id 与点对点/GetPlan 路径 | `planner/tare_planner`，内部持有一个 FAR 实例 |
| 异步探索生命周期（何时开始、何时结束） | `autonomy/task/exploration` |
| 算法代码（前沿提取、滚动静态栅格、视点） | 由 `autonomy_planning` 编译，供 task 调用 |

配置侧有一条硬约束：`tare_planner.far_planner_id` 指向的那个 id 必须在 `planner_plugins`
里挂载了 `FarPlanner`，否则构造阶段直接 AFATAL。缺省值是 `far_planner`。

还要知道它没做完的部分：视点管理器、OR-Tools 路由、上游点云栈的完整接线仍在推进，
`planner/tare_planner/README.md` 有一张逐项对照表，写明哪些已实现、哪些待接。选型前先读
那张表，比看算法名字可靠。

## 平滑与简化

规划器输出的是稠密折线，控制器需要的是曲率可用的序列。两者之间有两道处理，都由
`planning_options` 控制：

| 项 | 缺省 | 作用 |
|---|---|---|
| `auto_smooth_after_plan` | false | 规划完成后是否自动跑一次平滑 |
| `default_smoother_id` | `simple_smoother` | 用哪个平滑器 |
| `simple_smoother.w_data` | 0.2 | 与原路径的贴合权重 |
| `simple_smoother.w_smooth` | 0.3 | 平滑项权重 |
| `simple_smoother.max_iterations` | 1000 | 迭代上限 |
| `path_simplify_epsilon` | 0 | Douglas–Peucker 阈值；0 表示不简化 |

`path_simplify_epsilon` 保持 0 是有意的：控制器要连续前视点，简化会把这些点删掉。只有在
带宽或下游接口对点数敏感时才调大它。

## 小结

五个插件的差别集中在搜索空间与保证强度。选型看两点：需不需要最短保证、路径形态是否
重要。三条共同约束优先于算法选择；默认值按入口各写一份，换入口前先对齐那一行。

## 延伸阅读

- NavFn 细节：NavFn
- Dijkstra 细节：Dijkstra
- Theta* 细节：Theta*

上表的三处默认值分别写在 `planning/conf/planner.pb.txt`、`task/conf/navigator.pb.txt`、
`system/conf/exploration.pb.txt`，改之前先确认改的是哪一份。
