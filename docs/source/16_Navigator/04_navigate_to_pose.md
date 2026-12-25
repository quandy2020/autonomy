# 单点导航树

单点导航是最常用的一棵树。它的实际结构不是「定位→规划→跟随→判定」这样的四步串行，而是一棵
带恢复分支的嵌套树：外层管失败重试，中层每拍判断是否已经到达，内层一边跟随一边重规划。
本页按 `task/conf/behavior_tree/navigation/navigate_to_pose.xml` 的实际内容展开。

## 问题与适用场景

一次导航要同时满足三个互相干扰的要求：路径要跟住（控制连续）、路径要新鲜（障碍变化后重算）、
失败要能自愈（不能一遇阻就整单失败）。串行序列无法同时做到——跟随一开始，规划就停了。
因此这棵树用 `PipelineSequence` 让两者并行，用 `ReactiveFallback` 每拍判断到达，用
`RecoveryNode` 吸收瞬时失败。

| 场景 | 结论 | 理由 |
|---|---|---|
| 单目标点导航 | 首选 | 本页这棵树 |
| 多点依次导航 | 用 `navigate_through_poses.xml` | 多了目标剪枝与拼接 |
| 探索中的临时目标 | 用 `navigate_to_pose_exploration.xml` | 结构更薄，不重规划 |
| 需要精确末端朝向 | 需改规划器参数 | 当前树按位置判到达 |

## 数学原理

这棵树里真正可算的只有三处判据，其余是调度。

**到点判据。** 位置与朝向同时满足才算到达，朝向那一项在本树里被设成近乎失效：

$$
\text{reached}=\bigl(\lVert p-p_g\rVert\le 0.20\ \text{m}\bigr)\wedge
\bigl(|\Delta\psi|\le 3.15\ \text{rad}\bigr)
$$

$3.15\approx\pi$，而 $\Delta\psi\in[-\pi,\pi]$，所以朝向项恒成立。这是有意的：单点导航只要求到达，
朝向交给任务层或后续行为。要判朝向，把它改到 $0.1$–$0.2$ rad。

**重规划节拍。** `RateController` 每 $1/0.25=4$ 秒触发一次重规划。节拍与树 tick 是两个量：树每 10 ms
走一拍，重规划每 4 秒发生一次。把两者混为一谈，会误以为「树在跑」就意味着「路径在更新」。

**恢复预算。** 外层是 `RecoveryNode`（`number_of_retries="3"`），它只有两个子节点：

| 位置 | 节点 | 作用 |
|---|---|---|
| 第一个子节点 | `ReactiveFallback` `NavigateOrArrive` | 先判到点，否则跑整条规划与跟随链 |
| 第二个子节点 | `RoundRobin` `NavigationRecovery` | 三个恢复动作轮流 |

恢复侧的三个动作依次是 `BackUp`（退 0.55 m）、`ClearEntireCostmap`（清全局代价地图）、`Spin`（转 0.6 rad）。
`RoundRobin` 每次失败换下一个动作，三个轮完一遍才回到第一个；
而 `number_of_retries="3"` 是这条链路的总重试数。两个“三”含义不同，
不要相乘当成九次：每次重试只跑一个恢复动作。
三轮都失败才上报整体失败，所以单次恢复失败不等于任务结束。

## 树结构

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 200}}}%%
flowchart TD
  R["RecoveryNode · 3 次重试"] --> F["ReactiveFallback<br/>每拍重估"]
  R --> RR["RoundRobin · 恢复轮转"]
  F --> G["GoalReached<br/>位置容差 0.20 m"]
  F --> S["Sequence · 前置条件"]
  S --> P["InitialPoseReceived"]
  P --> T["TransformAvailable<br/>map→base_link"]
  T --> PS["PipelineSequence"]
  PS --> SEL["三个选择器<br/>Controller / Planner / Smoother"]
  PS --> RC["RateController · 0.25 Hz"]
  PS --> FP["FollowPath"]
  RC --> PSP["Sequence · PlanAndSmooth"]
  PSP --> CP["ComputePathToPose"]
  PSP --> SP["SmoothPath"]
  RR --> REC["恢复动作<br/>BackUp / ClearEntireCostmap / Spin"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class SEL entry
  class R,F,RR,S,PS,RC,PSP process
  class G,P,T,FP,CP,SP,REC data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

读这棵树的顺序是从上到下：先问「到了吗」，没到就检查前置条件，满足后进入并行段——选择器
确定用哪个插件，`RateController` 每 4 秒放行一次规划，`FollowPath` 一直跟随。整段失败则走
恢复子树，最多三轮。XML 里一共 19 个节点实例（`Sequence` 出现两次，其余各一次）；按 XML 里的 18 个不同节点名计，
图里为收窄画布把三个选择器合并为一个多行节点、三个恢复动作合并为一个多行节点，共画出 15 个节点框。

## 三个不显然的设计

第一，`GoalReached` 在**前面**而不是后面。放在 `ReactiveFallback` 左支意味着它每拍都被重估；
一旦位置进入容差，整棵树立刻成功，`FollowPath` 被 `halt`。如果把它放在序列末尾，跟随节点
不会自己返回成功，判定永远轮不到。

第二，`goal_reached_yaw_tol` 写的是 `3.15`，约等于 $\pi$。这不是笔误：规划器以
`use_final_approach_orientation: false` 运行，不会为了末段转向而绕行，若按 0.2 rad 判朝向，
每个到达点都会卡在最后一步。XML 注释里写清了这一点，等价于「按位置到达」。

第三，`RateController` 的 0.25 Hz 限制的是**完成一次**而不是「进入一次」。`ComputePathToPose`
处于 `RUNNING` 时每拍都会被 tick——规划是异步的，只在后续 tick 里轮询结果。源码注释写明了
这样做的理由：若把在途的规划也按 4 秒隔开，结果回来时已经超出 action 的超时预算，等于每轮
白算。这条不变式是它与通用实现的主要差别。

![RateController 的六条分支](images/fig_rate_controller.png)

这张图按 `tick()` 的顺序读。真正只出现在代码里、XML 里看不出来的有三处：

| 机制 | 值 | 影响 |
|---|---|---|
| 首次成功前的重试间隔 | 400 ms（常量 `kFirstPlanRetry`） | 与 `hz` 无关；`hz` 调大不会让它变慢 |
| 软失败 | 已有路径时 FAILURE → SUCCESS | 重规划失败不打断任务，`FollowPath` 继续跟旧路径 |
| 硬失败阈值 | 连续 3 次无路径失败 | 前两次返回 `RUNNING`，第 3 次才交给 `RecoveryNode` |

还有一条状态重置：黑板上的 `goal_epoch` 一变，`got_success_`、首次失败计数、
`first_time_` 全部清零。这就是换目标后 `FollowPath` 不会继续追旧终点的原因——
源码注释写的是「New 2D Goal: do not keep SUCCESS from the previous path」。

## 数据流与接口

黑板是唯一的通道。任务层通过 `SetupBlackboard` 注入输入，节点之间靠端口名互相交换：

| 键 | 写入者 | 读取者 | 说明 |
|---|---|---|---|
| `goal` | 任务层 | `GoalReached`、`ComputePathToPose` | 目标位姿 |
| `path` | `ComputePathToPose`、`SmoothPath` | `FollowPath` | 平滑后的路径，原地覆盖 |
| `path_revision` | `ComputePathToPose` | `FollowPath` | 路径版本号，变化即重新对齐 |
| `goal_epoch` | 任务层 | `RateController` | 换目标时作废上一次的成功状态 |
| `selected_planner` / `selected_controller` / `selected_smoother` | 三个 Selector | 对应 action | 运行时可切换插件 |
| `global_frame` / `robot_base_frame` | 配置 | `TransformAvailable`、`GoalReached` | 默认 `map` / `base_link` |

`SmoothPath` 把 `unsmoothed_path` 与 `smoothed_path` 都指向同一个 `{path}`，这是 xml 里的
原地替换写法：平滑成功则路径被覆盖，失败则原路径保留（节点返回失败，整段进入恢复）。

## 参数

树内联值来自 XML；插件 id 与插件库清单来自 `task/conf/navigator.pb.txt`；容差、周期与超时由常量或 `BtDefaults` 决定。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `number_of_retries` | int，XML 3 | 最多三轮恢复 | 调 0 等于没有恢复，一次失败就整段中止 |
| `RateController.hz` | double，XML 0.25 | 每 4 秒重规划一次 | 调高会持续重规划，算力与路径抖动都上升 |
| `GoalReached.goal_reached_tol` | double，XML `{goal_reached_tol}` → 常量 0.10 | 位置容差，米 | 小于控制器实际收敛半径时永远判不到点 |
| `GoalReached.goal_reached_yaw_tol` | double，XML 3.15 | 朝向容差，弧度 | 3.15 约等于 π，实际等于不判朝向 |
| `GoalReached.transform_tolerance` | double，XML 1.0 | 查 TF 的容忍时间，秒 | 过小在 TF 抖动时判失败 |
| `SmoothPath.max_smoothing_duration` | double，XML 1.0 | 平滑时间上限，秒 | 过小平滑被截断，路径仍带锯齿 |
| `SmoothPath.check_for_collisions` | bool，XML true | 平滑后是否做碰撞检查 | 关掉后平滑可能把路径推进障碍 |
| `FollowPath.max_path_poses` | int，XML 2048 | 一次提交给控制器的最大点数 | 小于路径点数时尾部被截断 |
| `BackUp.backup_dist` / `backup_speed` / `time_allowance` | double，XML 0.55 / 0.20 / 5.0 | 恢复后退的距离、速度与时限 | 速度过高时后退段没有减速余量 |
| `Spin.spin_dist` / `time_allowance` | double，XML 0.6 / 3.0 | 恢复原地转的弧长与时限 | 时限过短会在窄处转不完就失败 |
| `default_planner_id` | string，conf `far_planner` | 默认规划器 | 写成未注册的 id 时请求被拒 |
| `default_controller_id` | string，conf `policy_controller` | 默认控制器 | 同上；控制器与底盘运动学不符会原地打滑 |
| `default_smoother_id` | string，conf `simple_smoother` | 默认平滑器 | 同上 |
| `RemovePassedGoals.radius` / `along_track` | double，多点树 XML 0.6 / 0.35 | 判定「已通过」的横向与纵向阈值 | 过大跳过未到达的航点 |
| `RemoveInCollisionGoals.cost_threshold` | int，多点树 XML 253 | 代价 ≥ 253 的航点被剔除 | 调低会把贴障碍的合法航点也删掉 |
| `bt_loop_duration` | int，conf 10 ms（不生效） | 树 tick 周期 | 周期由 `BtDefaults` 按树写死，导航树 10 ms |
| `default_server_timeout` | int，conf 20000 ms（不生效） | action 超时 | `BtDefaults` 固定 20000 ms，改这里不变 |

:::{note}
**超时与周期以代码里的固定值为准。** `RateController` 的注释提到「3 秒 action 超时」，那是源码里对旧配置的描述。`navigator.pb.txt`
里写的 `default_server_timeout: 20000` 与 `bt_loop_duration: 10` 当前都没有读取点：超时由
`BtDefaults` 固定为 20000 ms，周期按树类型给出（导航 10 ms）。不变式本身与数值无关：在途的规划必须每拍轮询。
:::

`max_path_poses: 2048` 与全局代价地图 400×400 格对应：0.05 m 分辨率下对角线约 566 格，
2048 足够覆盖任意一条绕行路径，不会因为点数截断而丢末段。

## 与另外两棵树的差别

| 项 | 单点 `navigate_to_pose` | 多点 `navigate_through_poses` | 探索 `navigate_to_pose_exploration` |
|---|---|---|---|
| 外层 | `RecoveryNode` ×3 | `RecoveryNode` ×3 | `RecoveryNode` ×3 |
| 到达判定 | `GoalReached` 每拍重估 | 无 | 无 |
| 前置条件 | 定位、TF | 无 | 无 |
| 并行段 | `PipelineSequence` | `PipelineSequence` | 普通 `Sequence` |
| 重规划 | 0.25 Hz | 0.25 Hz | 仅在开始时规划一次 |
| 目标处理 | 单个 `goal` | `RemovePassedGoals`（0.6 m / 0.35 m）后拼接 | 单个 `goal` |
| 恢复动作 | 后退、清图、旋转 | 后退、清图、旋转 | 后退、清图、旋转 |

探索树用的是普通 `Sequence`，没有 `RateController`：跟随时不再重规划。这与探索任务的分工一致——
目标点由探索策略周期性地重新下发，树本身不需要自己刷新路径。代价是若中途被局部障碍挡住，
只能靠恢复动作脱困，不能靠重规划绕开。

## 使用指南

换默认插件不需要改树，只改 conf：

```text
# autonomy/task/conf/navigator.pb.txt
default_planner_id: "navfn_planner"
default_controller_id: "graceful_controller"
```

三个 `*Selector` 节点订阅 `planner_selector` / `controller_selector` / `smoother_selector` 话题，
所以也可以在运行中切换而不用重启。切换后黑板上的 `selected_*` 立刻生效，下一次规划或控制
就会用新插件。

想调整「多久重规划一次」，改 XML 里的 `hz`，不是改控制器频率：

```xml
<RateController hz="0.5">   <!-- 改为每 2 秒一次 -->
```

提高频率会线性增加规划开销。在 20 m × 20 m 图上 NavFn 一次规划约几十毫秒，0.5 Hz 仍有余量；
换成 FAR 或大范围地图时要重新评估。

想要求末端朝向，需要两处一起改：规划器打开 `use_final_approach_orientation`，同时把
`goal_reached_yaw_tol` 降到 0.2 左右。只改后者会让每个点都判失败。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 一直停在 `InitialPoseReceived` | 定位未初始化 | 先做初始位姿设置 |
| 停在 `TransformAvailable` | TF 链缺段 | 检查 `map → odom → base_link` |
| 路径算出但车不动 | `FollowPath` 失败或控制器未加载 | 看 `follow_path_error_code` |
| 到点后仍继续微调 | 位置容差过小或规划器未收敛 | 调控制器 `xy_goal_tolerance`（0.15）或 `navigation.cpp` 的 0.10 常量 |
| 每拍都在重规划 | `RateController` 被替换成普通实现 | 确认用的是本仓库实现 |
| 恢复动作连续后退 | 用了 `Sequence` 而非 `RoundRobin` | 换轮转节点 |
| 三轮恢复后失败 | 环境确实不可通行 | 属预期；需人工介入或换目标 |
| 换目标后仍走旧路径 | `goal_epoch` 未递增 | 任务层下发新目标时要更新该键 |

## 小结

这棵树的核心是三个位置选择：到达判定放前面（每拍重估）、规划与跟随放进 `PipelineSequence`
（并行）、恢复动作放进 `RoundRobin`（轮换）。`yaw_tol = 3.15` 与 `RateController` 的完成节流
是两处与通用实现不同的地方，改动前先读 XML 注释。

## 延伸阅读

- 控制节点语义：[行为树算法](02_bt_algorithms.md)
- 运行循环与取消：[行为树引擎](03_bt_engine.md)
- 节点清单与端口：[插件节点](05_bt_plugins.md)
- 规划器如何被调用：[NavFn 规划器](../08_Planning/03_navfn.md)
