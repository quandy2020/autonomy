# NavFn 规划器

NavFn 是这个仓库的默认全局规划器，`planner.pb.txt` 把 `default_planner_id` 设为
`navfn_planner`。它不逐格记录路径，而是先从目标点反向传播一张代价势场，再从起点沿势场
下降取出路径。理解「先传播、再下降」这两段，就能解释它的耗时分布与路径形态。

## 问题与适用场景

栅格地图上的全局规划要回答一个问题：在几千到几万个可通行格里，哪条链路的累计代价最小。
直接对每格做搜索只能回答一次查询；如果目标固定、起点频繁变化，重复搜索是浪费。NavFn 把
「目标到各处的代价」一次性算成势场，之后任意起点只需下降，不必重算搜索。

| 场景 | 结论 | 理由 |
|---|---|---|
| 中等规模静态地图（20 m 见方，0.05 m 分辨率） | 适合，默认选择 | 一次传播覆盖 40 万格，5 Hz 规划频率下余量充足 |
| 同一目标、多起点重复规划 | 适合 | 势场可复用，下降只与路径长度成正比 |
| 目标随任务频繁变化 | 一般 | 每次换目标都要重传播一次 |
| 大幅超出局部地图尺寸的园区 | 谨慎 | 全局代价地图固定为 20 m × 20 m，超界目标直接失败 |
| 需要任意角度直线路径 | 不适合 | 路径由八连通梯度下降产生，拐点是 45° 的倍数 |

## 数学原理

设栅格单元的通行代价为 $c(n)\in[0,254]$，从单元 $m$ 到相邻单元 $n$ 的边代价为
$c(n)\cdot\lVert m-n\rVert$。势场 $C(n)$ 定义为从 $n$ 走到目标的最小累计代价：

$$
C(n)=\min_{m\in N(n)}\bigl[C(m)+c(n)\cdot\lVert m-n\rVert\bigr],\qquad C(\text{goal})=0
$$

这是标准的 Dijkstra 递推。实现上由 `NavFn::propNavFnDijkstra` 用优先队列完成松弛，
`calcNavFnAstar` 打开后改用带启发式的 `propNavFnAstar`，把扩展上限压到
$\max(n_x n_y/20,\ n_x+n_y)$，用最优性换速度。

传播完成后路径并不按搜索树回溯，而是对势场做梯度下降：从起点出发，逐步移动到场势最小的
邻格，直到进入容忍半径。这一区别很重要——路径形状由势场的等值面决定，搜索树的父子关系
不参与，所以路径在开阔区会呈现沿等值线法向的走向，而不是搜索顺序的痕迹。

![NavFn 势场](images/fig_navfn_potential.png)

图中颜色越浅表示到目标的通行代价越小，粉线是从起点沿势场下降得到的路径。注意势场在障碍
后方出现明显的高值阴影区，路径会绕开它而不是贴近它。

梯度下降每步只比较八个邻居，单次取路径的开销是 $O(L)$，$L$ 为路径格数；传播阶段的开销
是 $O(N\log N)$，$N$ 为可通行格数。两者相差两个数量级，因此 NavFn 的耗时几乎全部花在
传播上。

## 数据流与接口

规划进程以 autolink action 对外服务，调用契约定义在 `automsgs/proto/actions/nav_actions.proto`。

| 接口 | 名称 | 用途 |
|---|---|---|
| action | `/compute_path_to_pose` | 单目标规划，最常用 |
| action | `/compute_path_through_poses` | 多点依次规划 |
| action | `/smooth_path` | 单独调用平滑器 |
| service | `/compute_path_to_pose` | 同步版本，便于脚本调用 |
| service | `/is_path_valid` | 校验一条路径当前是否仍然可通行 |
| 输出话题 | `/plan` | 最新全局路径，供可视化与控制订阅 |
| 输出话题 | `/global_costmap` | 全局代价地图，调规划前先看它 |

请求与响应字段：

| 字段 | 方向 | 含义 |
|---|---|---|
| `goal` | 请求 | 目标 `PoseStamped`，末位姿态是否生效取决于 `use_final_approach_orientation` |
| `start` | 请求 | 起点；`use_start` 为假时改用当前定位位姿 |
| `planner_id` | 请求 | 指定规划器，留空时取 `default_planner_id` |
| `path` | 响应 | `nav_msgs/Path`，含逐点位置与朝向 |
| `planning_time` | 响应 | 本次规划耗时，用于观测 5 Hz 预算是否吃紧 |
| `error_code` / `error_msg` | 响应 | 失败原因，映射到 `StatusCode` 枚举 |

规划器读全局代价地图，写 `/plan`，同时把路径交给控制端的 `FollowPath`。完整链路见
[控制架构](../09_Control/01_architecture.md)。

## 参数

参数定义在 `planning/proto/navfn_planner.proto`，默认值取自 `planning/conf/planner.pb.txt`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `tolerance` | double，0.1 | 离目标多近算到达，单位米 | 过大时路径在目标前 0.5 m 就结束，控制器反复微调；过小时目标被膨胀层覆盖会直接失败 |
| `use_astar` | bool，false | 用 A* 传播替代 Dijkstra | 目标远、障碍少时明显加速；代价反常时可能给出比 Dijkstra 更差的路径 |
| `allow_unknown` | bool，false | 是否允许穿越未知格 | 打开后路径可能进入未观测区，实车遇到玻璃或深色地面会直接撞上 |
| `use_final_approach_orientation` | bool，false | 末端是否对齐目标朝向 | 对接、充电桩场景必须打开；打开后窄处会绕行，路径变长 |

全局代价地图的四个参数直接决定势场形状，调规划前先确认它们：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `costmap.resolution` | double，0.05 | 栅格边长，单位米 | 改大到 0.1 后窄门洞消失；改小到 0.025 后同面积格数翻四倍，传播耗时翻倍 |
| `costmap.inflation_radius` | double，0.25 | 障碍膨胀半径 | 小于机器人内切半径时路径贴墙；过大时 0.6 m 宽的门口被判为不可通行 |
| `costmap.cost_scaling_factor` | double，12 | 膨胀代价的衰减指数 | 调大后惩罚集中贴障碍，路径贴墙；调小后整片区域代价趋同，规划失去避让倾向 |
| `costmap.lethal_cost_threshold` | int，65 | 占据栅格判为致命的阈值 | 建图输出常用 65 到 99 表示墙体，阈值高于建图上界时空地图看起来全通 |

## 使用指南

单次规划用 action 发送，命令是 `autolink action send_goal`，第一个参数是 action 名，
第二个是 JSON 目标，`--type` 指向 proto 类型：

```bash
autolink action send_goal /compute_path_to_pose \\
  '{"goal": {"header": {"frame_id": "map"}, "pose": {"position": {"x": 3.0, "y": 1.0}, "orientation": {"w": 1.0}}}, "planner_id": "navfn_planner"}' \\
  --type automsgs.actions.ComputePathToPoseAction.Goal
```

只验证一次规划是否成功时用同步服务，省去跟踪执行状态：

```bash
autolink service call /compute_path_to_pose \\
  '{"goal": {"pose": {"position": {"x": 2.0, "y": 0.0}}}, "planner_id": "navfn_planner"}' \\
  --type automsgs.actions.ComputePathToPoseAction.Goal --timeout 5
```

看规划结果前先确认代价地图已经起来，空的 `/global_costmap` 会让每次规划都返回失败：

```bash
autolink channel info /global_costmap
autolink channel hz /plan
```

切换规划器只改一处配置，不必改代码：

```text
# autonomy/planning/conf/planner.pb.txt
default_planner_id: "navfn_planner"   # 可改为 dijkstra_planner / theta_star_planner / far_planner
```

改了 `default_planner_id` 后要确认对应插件已在 `planner_plugins` 列表里注册，否则 action
直接返回无效插件错误。

规划频率由 `expected_planner_frequency: 5` 约束，即每 200 ms 一次。在 20 m × 20 m、
0.05 m 分辨率的图上，传播阶段通常占掉大部分预算；把地图尺寸减半，耗时会降到四分之一，
这是最有效的优化手段。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 立即返回失败，`planning_time` 近零 | 目标落在障碍、膨胀区或地图外 | 把目标移到可通行格，或检查全局代价地图是否收到 `/map` |
| 路径贴墙 | `cost_scaling_factor` 过大或 `inflation_radius` 过小 | 恢复 12 / 0.25 的默认组合再试 |
| 路径绕远、走到地图边缘 | `allow_unknown` 打开且未知区代价低 | 关闭 `allow_unknown` |
| 终点姿态对不上 | 未启用 `use_final_approach_orientation` | 打开该参数，并接受末段绕行 |
| 规划耗时超过 200 ms | 可通行格数过多或分辨率过细 | 缩小 `width`/`height`，或放大 `resolution` |
| 路径在障碍后突然折回 | 势场在窄通道里出现等值面脊线 | 打开 `auto_smooth_after_plan`，或改用 Theta* |

## 小结

NavFn 用一次反向传播换多次快速下降，耗时集中在传播阶段。四个规划参数决定到达判定、搜索
策略、未知区与末端姿态；四个代价地图参数决定势场形状，两者必须一起看。地图尺寸是性能
第一变量，减半即降四分之三。

## 延伸阅读

- 三种规划器的横向对比：[规划算法总览](02_planner_algorithms.md)
- 无启发式的基准实现：[Dijkstra 规划器](04_dijkstra.md)
- 任意角度路径：[Theta* 规划器](05_theta_star.md)
- 不依赖栅格的可见性图：[FAR 规划器](07_far_planner.md)
