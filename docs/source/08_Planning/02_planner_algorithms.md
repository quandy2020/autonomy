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
| 专用任务 | FAR、TARE | 可见性图 | 依任务定义 |

「栅格意义上的最优」不等于真实最短：八连通路径只能走 45 度倍数方向，实际长度比连续最
短路长。

## 数学原理

五个插件解的是同一个问题：在加权栅格上找一条从起点 $s$ 到目标 $t$ 的路径。差别只在两处——
谁有资格当父节点，以及估计函数准不准。

通用松弛式对每个被扩展的单元 $v$ 取

$$
g(v)=\min_{u\in N(v)}\left[g(u)+c(u,v)\right],\qquad g(s)=0
$$

$N(v)$ 是邻域，$c(u,v)$ 是边代价。Dijkstra 按 $g$ 出队，$h\equiv 0$，因此结果在栅格意义上最优。NavFn 的 `use_astar` 打开后换成 best-first 键 $k=C+\mathrm{h}$，$\mathrm{h}$ 取**到起点**的欧氏距离乘 50（即 `COST_NEUTRAL`）：

$$
\mathrm{h}(n)=\left\lVert n-n_{\text{start}}\right\rVert\cdot 50
$$

量的是到起点的距离，不是到目标的 octile 估计；扩展预算仍是完整的 $n_xn_y$ 周期，压缩到 5% 只
发生在遗留的 C 风格辅助函数里。`use_astar` 缺省为 false，配置在 `planning/conf/planner.pb.txt`。

Theta* 的差别在父节点：允许 $v$ 直接继承 $u$ 的父节点 $p(u)$，只要两点之间视线可通：

$$
\mathrm{parent}(v)=\arg\min_{p(u),\,u\in N(v)}\bigl[g(p(u))+\lVert p(u)-v\rVert\bigr],
\quad \text{s.t.}\ \mathrm{LOS}\bigl(p(u),v\bigr)
$$

视线检测替代逐格折线，路径因此更直；代价是每次候选都要沿直线采样判障，单次扩展比 Dijkstra 贵。
FAR 与 TARE 改用可见性图，代价取到已探索边界的测地距离，它们不承诺最短，承诺的是「还有地方可去」。

## 复杂度

| 规划器 | 时间复杂度 | 内存 | 说明 |
|---|---|---|---|
| Dijkstra | $O(N \log N)$ | 与格数成正比 | $N$ 为可通行格数 |
| NavFn | 同上 | 同上 | A* 键改变扩展顺序，量级不变 |
| Theta* | 高于 Dijkstra | 同上 | 每次扩展需视线检测 |
| FAR | 与可见性图规模相关 | 增量维护 | 适合大范围 |

视线检测是 Theta* 的主要开销：每次候选连接都要沿直线采样判障。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["起点 + 目标（map 系）+ 代价地图"] --> B["PlannerServer::createPlan"]
  B --> C["插件：navfn / dijkstra / theta* / far / tare"]
  C --> D["Path：header.frame_id = map，poses[]"]
  D -->|"显式调用 /smooth_path<br/>才平滑"| S["平滑"]
  D --> E["控制器或行为树"]
  S --> E

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,S,E process
  class A,D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 出错的表现 |
|---|---|---|
| 起点 | 当前位姿，map 系 | 用旧位姿会得到一条无法执行的路径 |
| 目标 | map 系的位姿 | 落在障碍或未知格时直接失败 |
| 代价地图 | 已膨胀的 `Costmap2D` | 未膨胀时路径贴墙 |
| 插件参数 | `tolerance`、`allow_unknown` 等 | 参数与插件不匹配时静默按默认值跑 |

| 输出 | 内容 | 说明 |
|---|---|---|
| `Path` | `header` 加重复的 `PoseStamped` | 定义在 `automsgs/proto/msgs/nav_msgs/path.proto` |
| 失败 | 无路径，日志给出原因 | 起点或目标不可达时不会返回空路径冒充成功 |

路径只保证几何连通，不保证可执行：曲率连续要靠平滑，速度与加速度要靠控制器。把这三段混在一起
调，会把「规划绕远」和「控制跟不上」当成同一个问题。

## 插件参数

三个插件的配置字段并不对称，下表按 `proto/*_planner.proto` 的原文列：

| 字段 | NavFn | Dijkstra | Theta* | 含义 |
|---|---|---|---|---|
| `tolerance` | 有 | 有 | 无 | 离目标多近算到达（米） |
| `allow_unknown` | 有 | 有 | 有 | 是否允许穿过未知栅格 |
| `use_final_approach_orientation` | 有 | 有 | 无 | 末段是否对齐终点朝向 |
| `use_astar` | 有 | 无 | 无 | 切换优先级键 $C$ 或 $C+\mathrm{h}$（缺省 false，即纯 Dijkstra 扩张） |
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
| 农田或清扫覆盖 | 不走规划插件 | 覆盖任务 `task/navigation/coverage` 直接调 Fields2Cover，见[覆盖作业规划](08_coverage_fields2cover.md) |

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

规划器输出的是稠密折线，控制器需要的是曲率可用的序列。`planning_options` 里与平滑相关的字段
分为两组：`simple_smoother` 的权重会被读取；`auto_smooth_after_plan` 与
`path_simplify_epsilon` 没有读取点。

| 项 | 缺省 | 作用 |
|---|---|---|
| `auto_smooth_after_plan` | false（不生效） | 规划完成后是否自动跑一次平滑 |
| `default_smoother_id` | `simple_smoother` | 登记名；实现固定为 SimpleSmoother |
| `simple_smoother.w_data` | 0.2 | 与原路径的贴合权重 |
| `simple_smoother.w_smooth` | 0.3 | 平滑项权重 |
| `simple_smoother.max_iterations` | 1000 | 迭代上限 |
| `path_simplify_epsilon` | 0（不生效） | Douglas–Peucker 阈值；没有读取点 |

当前实现不读 `path_simplify_epsilon`，调大也不会简化路径。需要减点只能在下游做，
或者给 `PlannerServer` 补上这段后处理。

## 使用指南

单起规划服务时用模块自带的可执行文件，配置里写清 `default_planner_id` 与各插件块：

```bash
export AUTONOMY_CONF_PATH=$PWD/src/autonomy/autonomy/planning/conf
autonomy.planning --conf=autonomy.pb.txt
```

三个入口的默认值不同，改之前先确认改的是哪一份：

| 入口 | 默认规划器 | 配置文件 |
|---|---|---|
| 单起规划服务 | `navfn_planner` | `planning/conf/planner.pb.txt` |
| 导航任务 | `far_planner` | `task/conf/navigator.pb.txt` |
| 自动探索 | `far_planner` | `system/conf/exploration.pb.txt` |

换插件只改 id，不改调用方。先确认插件已在 `planner_plugins` 里挂载，再改 `default_planner_id`；
只改后者会得到「请求的规划器不存在」。

验证一次规划，看的是路径点数与首尾位姿，不是「有没有返回」：

```bash
autolink channel echo /plan | head -c 400
```

首点应等于当前位姿、末点应落在目标容差内；点数接近单点则说明规划器退化成了直连。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即 AFATAL 找不到规划器 | `default_planner_id` 不在 `planner_plugins` | 先挂载插件，再改默认值 |
| 请求返回「未知 planner」 | id 拼错或用了别名却未归一 | 核对 `PlannerClassAliases()` 与配置 |
| 路径贴墙 | 代价地图未膨胀 | 查膨胀层半径，而不是换规划器 |
| 路径绕远 | `allow_unknown` 为假，未知区按禁行处理 | 按场景决定是否放行未知格 |
| 有路径但车走不动 | 曲率为折线、控制器跟不动 | 调用 `/smooth_path`（SimpleSmoother） |
| 规划超时 | 大图上可通行格太多 | 降分辨率、开 `use_astar`，或换 Theta* |

## 小结

五个插件的差别集中在搜索空间与保证强度。选型看两点：需不需要最短保证、路径形态是否
重要。三条共同约束优先于算法选择；默认值按入口各写一份，换入口前先对齐那一行。

## 延伸阅读

- NavFn 细节： [NavFn](03_navfn.md)
- Dijkstra 细节： [Dijkstra](04_dijkstra.md)
- Theta* 细节： [Theta*](05_theta_star.md)

上表的三处默认值分别写在 `planning/conf/planner.pb.txt`、`task/conf/navigator.pb.txt`、
`system/conf/exploration.pb.txt`，改之前先确认改的是哪一份。
