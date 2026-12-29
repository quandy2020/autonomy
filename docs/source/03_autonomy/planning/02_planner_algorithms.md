# 规划器总览

五个全局规划器插件分成三类：栅格搜索、任意角度搜索、专用任务规划。本页给出插件 id、别名、复杂度与默认值，用于选型。

![五个插件、别名与四处默认值](images/fig_planner_plugins.png)

五张卡片是 `planner_server.cpp` 里注册的五个类，卡片第二行是能直接写进配置的 id。同一个类可以有多个 id（例如 `far_planner` 与 `vista_planner` 都指向 `FarPlanner`），别名在`PlannerClassAliases()` 里归一后再查表。默认规划器不是全局唯一的：单起规划服务是`navfn_planner`，导航任务与自动探索都是 `far_planner`。

| 类别 | 规划器 | 搜索空间 | 保证 |
|---|---|---|---|
| 栅格搜索 | NavFn、Dijkstra | 八连通栅格 | 最优（在栅格意义上） |
| 任意角度 | Theta* | 栅格加视线连接 | 次优，但路径更短更直 |
| 专用任务 | FAR、TARE | 可见性图 | 依任务定义 |

「栅格意义上的最优」不等于真实最短：八连通路径只能走 45 度倍数方向，实际长度比连续最短路长。

| 规划器 | 时间复杂度 | 内存 | 拐点 | 适合 |
|---|---|---|---|---|
| Dijkstra | $O(N \log N)$ | 与格数成正比 | 多 | 兜底与对比基准 |
| NavFn | 同上 | 同上 | 多 | 通用，缺省 |
| Theta* | 高于 Dijkstra | 同上 | 少 | 宽敞环境 |
| FAR | 与可见性图规模相关 | 增量维护 | 少 | 大范围探索 |

视线检测是 Theta* 的主要开销：每次候选连接都要沿直线采样判障。拐点少不等于可执行——控制需要曲率连续，无论用哪个规划器都建议显式平滑。

## 数学原理

五个插件解的是同一个问题：在加权栅格上找一条从起点 $s$ 到目标 $t$ 的路径。差别只在两处——谁有资格当父节点，以及估计函数准不准。

通用松弛式对每个被扩展的单元 $v$ 取

$$
g(v)=\min_{u\in N(v)}\left[g(u)+c(u,v)\right],\qquad g(s)=0
$$

$N(v)$ 是邻域，$c(u,v)$ 是边代价。Dijkstra 按 $g$ 出队，因此结果在栅格意义上最优。NavFn 的`use_astar` 打开后换成 best-first 键，启发式取**到起点**的欧氏距离乘 50（即 `COST_NEUTRAL`）：

$$
\mathrm{h}(n)=\left\lVert n-n_{\text{start}}\right\rVert\cdot 50
$$

量的是到起点的距离，不是到目标的 octile 估计；扩展预算仍是完整的 $n_xn_y$ 周期，压缩到 5% 只发生在遗留的 C 风格辅助函数里。Theta* 允许 $v$ 直接继承 $u$ 的父节点 $p(u)$，只要两点视线可通：

$$
\mathrm{parent}(v)=\arg\min_{p(u),\,u\in N(v)}
\left[g(p(u))+\lVert p(u)-v\rVert\right]
$$

父节点只在这两点视线可通（$\mathrm{LOS}$）时才有资格候选。

FAR 与 TARE 改用可见性图，代价取到已探索边界的测地距离。它们不承诺最短，承诺的是「还有地方可去」。

## 数据流与接口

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

路径只保证几何连通，不保证可执行：曲率连续要靠平滑，速度与加速度要靠控制器。把这三段混在一起调，会把「规划绕远」和「控制跟不上」当成同一个问题。

单起规划服务时用模块自带的可执行文件，配置里写清 `default_planner_id` 与各插件块：

```bash
export AUTONOMY_CONF_PATH=\
  $PWD/src/autonomy/autonomy/planning/conf
autonomy.planning --conf=autonomy.pb.txt
```

验证一次规划看路径点数与首尾位姿，不是「有没有返回」：

```bash
autolink channel echo /plan | head -c 400
```

首点应等于当前位姿、末点应落在目标容差内；点数接近单点则说明规划器退化成了直连。

## 参数

三个插件的配置字段并不对称，下表按 `proto/*_planner.proto` 的原文列：

| 字段 | 出现在 | 缺省 | 含义 |
|---|---|---|---|
| `tolerance` | NavFn、Dijkstra | 0.1 | 离目标多近算到达，单位米 |
| `allow_unknown` | NavFn、Dijkstra、Theta* | false | 是否允许穿过未知栅格 |
| `use_final_approach_orientation` | NavFn、Dijkstra | false | 末段是否对齐终点朝向 |
| `use_astar` | NavFn | false | 切换优先级键 $C$ 或 $C+\mathrm{h}$，缺省即纯 Dijkstra 扩张 |
| `how_many_corners` | Theta* | 8 | 邻域取 4 或 8 |
| `w_euc_cost` / `w_traversal_cost` / `w_heuristic_cost` | Theta* | 见配置 | 欧氏、通行代价、启发式三者的权重 |
| `terminal_checking_interval` | Theta* | 5000 | 每隔多少次扩展检查一次取消 |

两处最常调：NavFn 的 `tolerance` 决定「离目标多近算到达」，过大停在远处、过小在障碍附近反复失败；Theta* 的 `how_many_corners` 从 8 降到 4，每步只扩展四个方向，路径随之只能走直角。

`planning_options` 里与平滑相关的字段分两组：`simple_smoother` 的权重会被读取，`auto_smooth_after_plan` 与 `path_simplify_epsilon` 没有读取点。

| 项 | 缺省 | 作用 |
|---|---|---|
| `auto_smooth_after_plan` | false（不生效） | 规划完成后是否自动跑一次平滑 |
| `default_smoother_id` | `simple_smoother` | 登记名；实现固定为 SimpleSmoother |
| `simple_smoother.w_data` | 0.2 | 与原路径的贴合权重 |
| `simple_smoother.w_smooth` | 0.3 | 平滑项权重 |
| `simple_smoother.max_iterations` | 1000 | 迭代上限 |
| `path_simplify_epsilon` | 0（不生效） | Douglas–Peucker 阈值；没有读取点 |

调大 `path_simplify_epsilon` 不会简化路径。需要减点只能在下游做，或者给 `PlannerServer` 补上这段后处理。

## 使用指南


| 需求 | 选择 | 理由 |
|---|---|---|
| 通用导航 | NavFn | 成熟、参数齐全 |
| 需要基准对比 | Dijkstra | 语义最清晰 |
| 通道宽敞、希望少拐点 | Theta* | 视线连接减少折线 |
| 未知区域探索 | FAR | 增量维护可见性 |
| 未知区域探索（带路径优化） | TARE | 点对点与 GetPlan 复用 FAR 的可见性图 |
| 农田或清扫覆盖 | 不走规划插件 | 覆盖任务直接调 Fields2Cover，见[覆盖作业规划](08_coverage_fields2cover.md) |

选之前先过三条与算法无关的约束：地图要健康（膨胀合理、障碍及时）、目标要在可通行区域、起点要用当前位姿。规划失败大多出在这三条，排查也按这个顺序。

TARE 要分清三件事：插件 id 与点对点路径在 `planner/tare_planner`（内部持有一个 FAR 实例）；异步探索生命周期在 `autonomy/task/exploration`；算法代码由 `autonomy_planning` 编译。配置侧有一条硬约束：`tare_planner.far_planner_id` 指向的 id 必须在 `planner_plugins` 里挂载了`FarPlanner`，否则构造阶段直接 AFATAL。它没做完的部分（视点管理器、OR-Tools 路由、点云栈接线）记在 `planner/tare_planner/README.md` 的逐项对照表里，选型前先读那张表。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即 AFATAL 找不到规划器 | `default_planner_id` 不在 `planner_plugins` | 先挂载插件，再改默认值 |
| 请求返回「未知 planner」 | id 拼错或用了别名却未归一 | 核对 `PlannerClassAliases()` 与配置 |
| 路径贴墙 | 代价地图未膨胀 | 查膨胀层半径，而不是换规划器 |
| 路径绕远 | `allow_unknown` 为假，未知区按禁行处理 | 按场景决定是否放行未知格 |
| 有路径但车走不动 | 曲率为折线、控制器跟不动 | 调用 `/smooth_path`（SimpleSmoother） |
| 规划超时 | 大图上可通行格太多 | 降分辨率、开 `use_astar`，或换 Theta* |
