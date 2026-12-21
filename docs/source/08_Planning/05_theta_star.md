# Theta* 规划器

八连通栅格搜索的路径只能沿 45° 的倍数走，在空地上也会出现锯齿。Theta* 允许节点直接连到
「看得见」的祖先节点，从而得到接近直线的路径。本仓库的实现是标准 Theta*：扩展方式与 A*
相同，差别只在父节点更新时多一次视线检查。

## 问题与适用场景

栅格搜索有一个结构性缺陷：路径长度受方向离散化限制。即使障碍稀疏，路径也会在每一格拐
一次，控制器必须不停地修正航向。把路径做完再平滑是一种办法，但在搜索阶段就允许任意角度
连接更彻底——前提是能快速判断两点之间是否有障碍。

| 场景 | 结论 | 理由 |
|---|---|---|
| 开阔室内、长走廊 | 首选 | 直线段把拐点数从几十个降到个位数 |
| 窄通道、密集障碍 | 不适合 | 视线检查频繁失败，退化成 A* 并多付检测开销 |
| 需要曲率连续路径 | 仍需后处理 | 直线段之间是尖角，控制器需要曲率连续 |
| 大面积高分辨率地图 | 谨慎 | 每次扩展都要做视线采样，开销高于 A* |

## 数学原理

Theta* 与 A* 共用 $f(n)=g(n)+h(n)$，唯一差别在松弛。设当前节点为 $c$，其父节点为
$p(c)$，候选邻格为 $n$，则分两种情况：

$$
g(n)=
\begin{cases}
g(p(c))+w_{\text{euc}}\lVert p(c)-n\rVert & \text{若 } p(c)\ \text{与}\ n\ \text{之间视线通畅}\\
g(c)+w_{\text{euc}}\lVert c-n\rVert & \text{否则}
\end{cases}
$$

视线通畅时，$n$ 的新父节点直接设为 $p(c)$，路径因此跳过 $c$，得到一条直线段；否则退回普通
A* 的逐格连接。通行代价先除以 252 再乘权重，所以 252 一格正好加一个 $w_{\text{traversal}}$：

$$
\text{cost}(n)=w_{\text{euc}}\cdot\text{dist}+w_{\text{traversal}}\cdot\frac{c(n)}{252}
$$

未知格不参与这个归一化：`traversalCost` 见到 `NO_INFORMATION` 直接返回整个 $w_{\text{traversal}}$，
等价把未知格当成最贵的一档，而不是按 255 缩放。

启发式取欧氏距离乘以 $w_{\text{heuristic}}$。源码在 `planning/planner/theta_star/`，
`lineOfSight` 沿两点连线采样判障，`terminal_checking_interval` 控制取消检查的间隔。

![Theta* 与八连通折线](images/fig_theta_star.png)

同一张图、同一组障碍：虚线是八连通折线的 17 段，实线是经过视线检查后的 3 段直线。路径没有
穿过任何一个障碍块，说明松弛确实做了视线判定，而不是简单地把首尾连起来。

代价是最优性：栅格上的最短路径不等于连续空间的最短路径，Theta* 得到的路径长度是连续最短路
的近似，比八连通折线短一截，环境越开阔差距越明显。

## 数据流与接口

与 NavFn、Dijkstra 共用同一个规划服务，靠 `planner_id` 区分。

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/compute_path_to_pose` | `planner_id` 填 `theta_star_planner` |
| 输入 | 代价地图快照 | 规划开始时复制一份，避免规划途中地图被改写 |
| 输入 | 起点、目标位姿 | 起点来自定位，目标来自任务层 |
| 输出 | `/plan` | 由若干直线段组成的路径 |

规划器在开始时把代价地图拷进 `planning_costmap_copy_`，之后的视线检测与代价查询都读这份
副本。好处是单次规划内地图一致，代价是每次规划多一次内存拷贝，20 m × 20 m、0.05 m 分辨率
的图是 400 × 400 格，约 156 KB。

## 参数

参数定义在 `planning/proto/theta_star_planner.proto`，默认值取自
`planning/conf/planner.pb.txt` 的 `theta_star` 段。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `how_many_corners` | int32，8 | 邻域连接数，4 或 8 | 改成 4 后路径只能走直角，Theta* 的直线连接失去意义 |
| `allow_unknown` | bool，false | 是否允许穿越未知格 | 打开后路径进入未观测区；室内应保持关闭 |
| `w_euc_cost` | double，2.0 | 欧氏距离权重 | 调大后路径更短但更贴障碍；调小到 1 以下会让启发式同步缩小，扩展量上升 |
| `w_traversal_cost` | double，1.0 | 通行代价权重 | 调小后路径敢走膨胀区，贴墙；调大后宁可绕远 |
| `w_heuristic_cost` | double，1.0 | 启发式权重 | 大于 1 时更快但可能非最优；小于 1 时扩展量上升 |
| `terminal_checking_interval` | int32，5000 | 每扩展多少格检查一次取消 | 调小响应取消更快，但检查本身有开销 |

注意 `w_euc_cost` 与 `w_heuristic_cost` 必须匹配：proto 注释规定，当 `w_euc_cost` 小于 1 时
启发式权重应取同值，否则启发式会高估剩余代价，路径质量下降。

## 使用指南

指定 Theta* 规划：

```bash
autolink action send_goal /compute_path_to_pose \\
  '{"goal": {"header": {"frame_id": "map"}, "pose": {"position": {"x": 6.0, "y": 0.0}}}, "planner_id": "theta_star_planner"}' \\
  --type automsgs.actions.ComputePathToPoseAction.Goal
```

对比三种规划器的路径点数，可以直接看出直线连接的收益：

```bash
autolink channel hz /plan            # 规划频率是否稳定在 5 Hz
autolink channel info /global_costmap # 地图尺寸与分辨率
autolink node info planner_server     # 已注册的规划器插件
```

路径拿到后不要直接交给控制器。直线段之间存在尖角，曲率在这里是无穷大，控制器会在拐点处
减速到零再转向。平滑要显式调 `/smooth_path`：`auto_smooth_after_plan` 没有读取点，
写进配置也不会自动执行。

```text
# autonomy/planning/conf/planner.pb.txt
simple_smoother {
  w_data: 0.2
  w_smooth: 0.3
  refinement_num: 2
}
```

`simple_smoother` 用迭代优化同时约束「贴近原路径」与「曲率平滑」，两个权重分别是
`w_data: 0.2` 与 `w_smooth: 0.3`，`refinement_num: 2` 表示做两轮细化。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 路径从两个障碍的接触点穿过 | 视线采样的格中心没有落在障碍格上 | 降低采样步长，或把膨胀半径调大 1 到 2 格 |
| 规划耗时明显高于 NavFn | 每次扩展都做视线检测 | 减少 `how_many_corners`，或换回 NavFn |
| 路径贴墙 | `w_traversal_cost` 过小 | 恢复到 1.0，同时确认膨胀层已启用 |
| 平滑后路径穿过障碍 | 平滑器只看几何距离 | 打开 `enforce_path_inversion`，或在平滑后重做碰撞校验 |
| 大图上频繁超时 | 视线检测是 $O(L)$，$L$ 为线段长度 | 缩小地图，或提高 `w_heuristic_cost` 减少扩展 |

## 小结

Theta* 用一次视线检查换掉一串拐点，扩展逻辑与 A* 相同，区别只在父节点可以跨级连接。它的
路径更短、更直，但仍需平滑才能被控制器良好执行；密集障碍场景不如直接用 NavFn。

## 延伸阅读

- 无视线检查的基准：[Dijkstra 规划器](04_dijkstra.md)
- 默认规划器：[NavFn 规划器](03_navfn.md)
- 不依赖栅格的可见性图：[FAR 规划器](06_far_planner.md)
