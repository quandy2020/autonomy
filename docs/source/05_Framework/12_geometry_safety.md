# 几何安全与目标适配

`autonomy/common/navigation/` 有十九个文件，被规划域引用十五处，却一直没人写过页面。它是 FAR 的边校验、
TARE 的路线可见性、以及原生命令门控共同的几何底座。

这一层只回答三件事：**这个位姿站得下吗**、**这条线段扫过去撞不撞**、**目标被挡住时换哪个位姿**。
三层依次叠起来，上层不重新实现几何。

![三层栈、Clearance 的几何含义与线段的自适应细分](images/fig_geometry_safety.png)

左格是三层职责，中格是距离场如何折算成到障碍的净距，右格是线段检查的细分判据。底部两块是格子的高度
语义与 `SafetyOptions` 的缺省值。

## 问题与适用场景

| 你要判断的 | 用哪个入口 |
|---|---|
| 一个位姿能否停下 | `GeometrySafety::VerifyPose(pose, extra_padding)` |
| 一段直线能否扫过去 | `VerifySegment(from, to)` |
| 整条路径能否走 | `VerifyPath(path)` |
| 从起点能到多远 | `ReachabilityField` |
| 目标被墙挡住怎么办 | `GoalAdapter::Adapt(input)` |

它显式声明自己不是三维 ESDF，也不认证未观测到的动态障碍。这句话写在类注释里，用的时候要当真。

## 地图单元：2.5D 的三种高度

每个格子存三样东西：状态、地面高度、天花板高度。

| 字段 | 取值 | 含义 |
|---|---|---|
| `state` | `kFree` / `kOccupied` / `kUnknown` | 可通行、占用、未测 |
| `floor_height` | 米 | 实测地面高度 |
| `ceiling_height` | 米，可为 $+\infty$ | 实测上方边界 |

天花板那一列的语义要分清：$+\infty$ 表示「明确已知上方无界」，是**测过的结论**；$-\infty$ 与 NaN 表示
表面几何未知，会让该位姿直接失败。把两者都当「没有天花板」会让低矮管道从检查里漏掉。

## Clearance：距离场减两项再取小

到障碍的净距不是直接读距离场，那只是格心到最近不可通行格的距离。位姿可能不落在格心，格本身也有
半个对角线的尺寸：

$$
c(p) = \max\Bigl(0,\ \min\bigl(d_{\text{field}}(c) - \tfrac{\Delta}{\sqrt{2}} - \lVert p - c \rVert,\ d_{\text{border}}(p)\bigr)\Bigr)
$$

其中 $c$ 是位姿所在格的中心，$\Delta$ 是分辨率。减 $\Delta/\sqrt{2}$ 是把格心距离保守地缩到格内任意点
都能成立的下界（格的半对角线），再减 $\lVert p-c \rVert$ 用的是距离函数的 Lipschitz 性质——离格心越远，
下界就得越保守。最后与「到地图边界的最小距离」取小，避免贴着图边判定为安全。

距离场在**构造检查器时**算一次：先按列做一维平方距离变换，再按行做一遍，最后开方并乘分辨率。可分离的两趟变换让复杂度与格数线性相关，同一张图只算一次；地图变了就得重建检查器。

## VerifyPose：四类拒绝

校验半径是三者之和：`robot_radius + horizontal_margin + extra_padding`。判定顺序固定：

| 顺序 | 检查 | 失败原因串 |
|---|---|---|
| 1 | 位姿与额外余量有限、余量非负 | `invalid pose or padding` |
| 2 | 位姿在图内 | `outside map` |
| 3 | 净距不小球半径 | `insufficient horizontal clearance` |
| 4 | 圆覆盖到的每个格都可通行 | `unknown or occupied footprint` |
| 5 | 足迹内地面高差 | `floor step exceeds limit` |
| 6 | 垂直净空 | `insufficient vertical clearance` |

第 4 步用的是圆与格的重叠判定，不是「取包围盒里的格」——包围盒会把斜角上的安全位姿误判为危险。
第 5、6 步只统计有高度证据的格：

$$
\max(\text{floor}) - \min(\text{floor}) \le \texttt{max\_floor\_step}
\qquad
\min(\text{ceiling}) - \max(\text{floor}) \ge h_{\text{robot}} + m_{\text{vertical}}
$$

两个不等式的方向容易记反：前者限制**起伏**（同一足迹内最高与最低地面之差），后者要求**净高**（最低天花板
减去最高地面）。缺省值 $0.08$ 米与 $0.60 + 0.05$ 米，分别对应「跨过路沿」和「钻过横梁」。

## VerifySegment：自适应细分

把一条线段切成若干子段逐段查会漏掉中间的凸起，用固定步长又会慢。这里的做法是利用一个几何事实：

> 子段用参数区间 $[\alpha,\beta]\subset[0,1]$ 表示，扫掠足迹一定落在以中点为中心、
> 半径 $\rho=\tfrac{1}{2}L(\beta-\alpha)$ 的圆内，$L=\lVert b-a\rVert$ 是整段长度。

所以只要在这个**扩张后的圆**上做一次 `VerifyPose`，就能覆盖整段子段。判定分三种情况：

| 扩张圆结果 | 中点本身结果 | 处理 |
|---|---|---|
| 通过 | — | 整段通过，不再细分 |
| 不通过 | 通过 | 说明障碍在两端附近，对半分继续查 |
| 不通过 | 不通过 | 直接拒绝，报中点那个具体原因 |

递归最多 30 层，余量小于 $10^{-8}$ 时停止；整次检查上限 20 万次，线段长度与分辨率之比超过 $10^6$ 直接
判超预算。源码注释里写明了为什么不用固定补边：给端点加固定余量会让「紧贴障碍的机器人无法朝远离障碍
的方向移动」——这是一个被修过的真实缺陷。

`VerifyPath` 在此基础上逐段串起来，任一段失败就把该段的净距与原因往上抛，路径首点的位姿先单独查一次。

## 两种未知放行

默认情况下 `kUnknown` 一律拒绝。有两种受控例外，各自的适用范围完全不同：

| 选项 | 放行什么 | 边界 |
|---|---|---|
| `startup_support` | 起点周围一小块自遮挡的未知格 | 只闭合未知格，已观测的占用或冲突表面永不覆盖；不写回地图 |
| `allow_unknown` | 路线模型里所有未知格 | 只给规划用；命令层仍拒绝把车开进未认证空间 |

第一条解决「机器人一开始被自己的机身挡住一圈，导致原地判定不通过」；第二条解决「探索要穿过未建图区域
才能到前沿」。两者的共同点是：都不修改地图数据，只在判定时临时放宽。

## 可达性与目标适配

`ReachabilityField` 以起点为源、在安全约束下做有界膨胀，给出到任意位姿的距离与路径。它有两个显式
预算：最大扩展次数与取消回调，用完后 `budget_exhausted()` 为真、`canceled()` 记录是否被取消——这两
个标志是给上层做「算不完就换策略」用的，不是异常。

目标适配在 `goal_adapter` 里，把「目标被挡住」拆成可区分的状态，而不是一个笼统的失败：

| 枚举 | 取值 | 作用 |
|---|---|---|
| `GoalMode` | 精确、近似、区域兜底、未知区域接近 | 允许放宽到什么程度 |
| `GoalIssue` | 11 种，含感知不可靠、目标被占、路径被堵、语义未确认、预算耗尽等 | 失败原因码 |
| `CompletionPolicy` | 只认精确、接受近似、接受区域 | 完成判定口径 |

同目录下的 `pose_sampler`、`pose_scorer`、`goal_regions`、`goal_confirmation` 只被 `goal_adapter`
自己引用，外部唯一的入口是 `task/exploration/integration/goal_pose_adapter.hpp`。也就是说：**换目标策略
要动的是 adapter，而不是这四个零件**。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `robot_radius` | double，0.20 m | 圆形足迹半径 | 小于实际外形时贴着障碍走 |
| `horizontal_margin` | double，0.05 m | 水平附加余量 | 调到 0 等于不留控制误差 |
| `robot_height` | double，0.60 m | 车身高度 | 低估会钻进低矮通道 |
| `vertical_margin` | double，0.05 m | 垂直附加余量 | 同上 |
| `max_floor_step` | double，0.08 m | 足迹内允许的地面高差 | 调大能上路沿，但颠簸被判为可通过 |
| `allow_unknown` | bool，false | 是否放行未知格 | 打开后路线可穿未建图区，但命令层仍会拒 |
| `startup_support` | std::optional<StartupSupportRegion>，空 | 起点自遮挡闭合区 | 不设时原地判定可能一开始就不通过 |

## 使用指南

最省事的用法是先建一次检查器，然后把候选位姿与线段都过一遍：

```cpp
#include "autonomy/common/navigation/safety.hpp"

using autonomy::navigation::GeometrySafety;
using autonomy::navigation::SafetyOptions;

SafetyOptions options;          // 按实际车型改 robot_radius 与 robot_height
GeometrySafety safety(map, options);

const auto pose = safety.VerifyPose(candidate);
if (!pose.safe) return reject(pose.reason);

const auto segment = safety.VerifySegment(from, to);
if (!segment.safe) return reject(segment.reason);
```

`SafetyResult` 里的 `clearance` 是全程净距的下界，可以拿去做「离墙多近」的排序，但它是保守下界，不是
真实最近距离。用它做可视化没问题，拿它做精确测量会偏小。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 起点判定就不通过 | 机身自遮挡的未知格被算成危险 | 设 `startup_support`，或换一个已知自由起点 |
| 明明空旷却报净空不足 | 天花板高度被置成 0 或 $+\infty$ 用错 | 确认未知用 NaN/$-\infty$，无界用 $+\infty$ |
| 能过路沿但过不了门槛 | `max_floor_step` 与真实高差不匹配 | 按实际越障能力设，别按视觉判断调 |
| 机器人贴墙后动不了 | 固定补边过保守 | 用 `VerifySegment`，不要自己加固定余量 |
| 长线段检查超时 | 长度过大或场景极碎 | 拆成短段，或提高分辨率 |
| 空旷处报连续净距未确认 | 细分到 30 层或余量小于 $10^{-8}$ 米仍未通过 | 看该段是否跨薄墙；拆段或提高分辨率 |
| 探索路线被判不可行 | `allow_unknown` 没开 | 路线模型开它；命令层仍单独把关 |
| 目标被挡后一直重试原目标 | 没用 `GoalAdapter` 的 `GoalIssue` 分支 | 按原因码分流，别把失败当超时重试 |

## 小结

这三层共用一份 2.5D 栅格：`Clearance` 把距离场折算成保守净距，`VerifyPose` 用圆形足迹查四类失败，
`VerifySegment` 用「中点圆包住整段」的几何事实做自适应细分，`ReachabilityField` 在安全约束下算可达范围，
`GoalAdapter` 按 11 个原因码决定目标怎么改。它明确不是三维 ESDF，也不认证动态障碍——这条边界比任何
参数都重要。

## 延伸阅读

- 命令出口怎么用它：[探索局部控制的原生输入与命令校验](../09_Control/controller/09_native_exploration_io.md)
- 谁消费栅格视图：[FAR：增量可见性图规划器](../08_Planning/06_far_planner.md)
- 观测证据怎么进来：[观测契约：只读视图与损失记账](11_observation_contract.md)
- 三维执行侧的另一套准入：[SanD 的物理时间轨迹与执行安全](../09_Control/controller/08_sand_execution_safety.md)

接下来读：[优化器地图：哪个求解器在跑哪一段](13_solver_landscape.md)。
