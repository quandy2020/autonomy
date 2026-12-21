# Dijkstra 规划器

Dijkstra 是最容易讲清楚的栅格规划器：从起点按代价由小到大扩展，第一次弹出目标时的路径
就是栅格意义上的最优路径。它在本仓库里的角色是基准与兜底——当别的规划器给出可疑结果时，
用它在同一张代价地图上重算一次，就能判断问题出在搜索策略还是代价配置。

## 问题与适用场景

栅格规划的核心是一个最短路问题：单元之间的连线带代价，求总代价最小的通路。加入启发式可以
大幅减少扩展量，但启发式本身是「到目标的距离估计」，一旦实际代价分布与估计不符，就会
产生偏差。Dijkstra 不含任何估计，代价怎么配、路径就怎么走，这是它作为对照组的价值。

| 场景 | 结论 | 理由 |
|---|---|---|
| 算法对照与回归测试 | 首选 | 无启发式，结果只由代价决定 |
| 代价分布反常（人为权重、禁行区） | 适合 | 不会因估计偏差漏掉低代价通路 |
| 在线高频规划 | 不适合 | 扩展量约为 A* 的五倍，5 Hz 预算吃紧 |
| 大地图长距离 | 不适合 | 扩展量与面积成正比，20 m 见方已接近上限 |
| 需要任意角度路径 | 不适合 | 八连通路径，拐点受限于 45° |

## 数学原理

设 $c(n)$ 为单元 $n$ 的通行代价，$\lVert m-n\rVert$ 为单元间距（四邻域为 1，对角为
$\sqrt2$），则从起点 $s$ 出发的最短代价满足递推：

$$
g(n)=\min_{m\in N(n)}\bigl[g(m)+c(n)\cdot\lVert m-n\rVert\bigr],\qquad g(s)=0
$$

用优先队列按 $g$ 递增弹出，弹出顺序即扩展顺序。因为没有 $h(n)$，队列只按已付出的代价排序，
前沿在无遮挡区域呈近似圆形扩张：

![Dijkstra 扩展前沿](images/fig_search_dijkstra.png)

同一张图、同一组障碍下换成 $f(n)=g(n)+h(n)$、$h$ 取欧氏距离，扩展被压缩到起点与目标之间
的带状区域，扩展格数从 394 降到 79：

![A* 与 Dijkstra 的扩展前沿对比：路径相同，扩展量相差近五倍](images/fig_search_astar.png)

两张图的差别就是启发式的全部价值：路径相同，扩展量相差近五倍。仓库里的 NavFn 打开
`use_astar` 走的就是右边这条路线。

复杂度为 $O(N\log N)$，$N$ 为可通行格数，主要开销在优先队列。八连通路径的另一个后果是
长度偏差：真实最短路是任意角度的直线，八连通只能沿着 45° 的倍数走，绕过障碍时路径会比
理论最短长约 8%。

## 数据流与接口

Dijkstra 与 NavFn 共用同一个规划服务，只是 `planner_id` 不同。接口契约见
`automsgs/proto/actions/nav_actions.proto`。

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/compute_path_to_pose` | 单目标；`planner_id` 填 `dijkstra_planner` |
| action | `/compute_path_through_poses` | 多点依次规划 |
| 输入 | 全局代价地图 | 来自 `/map`，经 static / obstacle / inflation 三层叠加 |
| 输出 | `/plan` | `nav_msgs/Path`，逐点位置与朝向 |

请求里真正影响 Dijkstra 的只有三处：目标位姿、`use_start`（是否使用外部给的起点）、
以及 `planner_id`。其余字段由服务端补齐。

## 参数

参数定义在 `planning/proto/dijkstra_planner.proto`，默认值取自 `planning/conf/planner.pb.txt`
的 `dijkstra` 段。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `tolerance` | double，0.1 | 离目标多近算到达，单位米 | 过大时路径在目标前停下，控制器反复微调；过小时目标被膨胀覆盖即规划失败 |
| `allow_unknown` | bool，false | 是否把未知格当成可通行 | 打开后路径会穿未观测区，实车遇玻璃、镜面直接撞上 |
| `use_final_approach_orientation` | bool，false | 末端是否对齐目标朝向 | 对接类任务必须打开；打开后窄通道末段会绕行，路径变长 |

三个参数都不改变搜索本身，只改变终止条件与可通行集合。想调整搜索行为，改的是代价地图，
不是这三个开关。

## 使用指南

显式指定 Dijkstra，其余与默认规划器一致：

```bash
autolink action send_goal /compute_path_to_pose \\
  '{"goal": {"header": {"frame_id": "map"}, "pose": {"position": {"x": 4.0, "y": 2.0}}}, "planner_id": "dijkstra_planner"}' \\
  --type automsgs.actions.ComputePathToPoseAction.Goal
```

做对照实验时把同一个目标分别发给两个规划器，比较返回的 `planning_time` 与路径长度：

```bash
autolink action send_goal /compute_path_to_pose \\
  '{"goal": {"pose": {"position": {"x": 4.0, "y": 2.0}}}, "planner_id": "navfn_planner"}' \\
  --type automsgs.actions.ComputePathToPoseAction.Goal
```

两者的路径应当相同或代价相同；如果不同，说明 `navfn.use_astar` 打开后启发式与代价不匹配，
这种情况下把 `use_astar` 关掉即可回到一致结果。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 规划耗时随地图面积线性上升 | 无启发式，扩展覆盖全可达区 | 缩小地图，或改用 NavFn 并打开 `use_astar` |
| 路径在门口折返 | 膨胀层把门洞判为致命 | 检查 `inflation_radius` 与 `lethal_cost_threshold` |
| 路径拐点密集、控制器抖动 | 八连通路径只有 45° 方向 | 调用 `/smooth_path`（SimpleSmoother），或换 Theta* |
| 目标明明可达却返回失败 | 目标格代价 ≥ 致命阈值 | 把目标移到低代价格，或降低膨胀半径 |
| 与 NavFn 结果不一致 | NavFn 打开了 `use_astar` | 关闭该开关后重测 |

## 小结

Dijkstra 的价值是可解释与可对照：代价怎么累积、为什么选这条路径，都能逐格追。它的扩展量
约为 A* 的五倍，在线高频规划不划算，作为基准与兜底使用。

## 延伸阅读

- 默认规划器与势场传播：[NavFn 规划器](03_navfn.md)
- 任意角度路径：[Theta* 规划器](05_theta_star.md)
- 三种规划器对照：[规划算法总览](02_planner_algorithms.md)
