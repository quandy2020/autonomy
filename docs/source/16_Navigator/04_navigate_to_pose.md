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

## 树结构

```mermaid
flowchart TD
  R[RecoveryNode · 3 次重试] --> F[ReactiveFallback · 每拍重估]
  R --> RR[RoundRobin · 恢复动作轮转]
  F --> G[GoalReached · 位置容差 0.20 m]
  F --> S[Sequence · 前置条件]
  S --> P[InitialPoseReceived]
  S --> T[TransformAvailable · map→base_link]
  S --> PS[PipelineSequence]
  PS --> C1[ControllerSelector]
  PS --> C2[PlannerSelector]
  PS --> C3[SmootherSelector]
  PS --> RC[RateController · 0.25 Hz]
  RC --> PSP[Sequence · PlanAndSmooth]
  PSP --> CP[ComputePathToPose]
  PSP --> SP[SmoothPath]
  PS --> FP[FollowPath]
  RR --> B[BackUp · 0.55 m]
  RR --> CC[ClearEntireCostmap]
  RR --> SPN[Spin · 0.6 rad]
```

读这棵树的顺序是从左到右：先问「到了吗」，没到就检查前置条件，满足后进入并行段——选择器
确定用哪个插件，`RateController` 每 4 秒放行一次规划，`FollowPath` 一直跟随。整段失败则走
恢复子树，最多三轮。

## 三个不显然的设计

第一，`GoalReached` 在**前面**而不是后面。放在 `ReactiveFallback` 左支意味着它每拍都被重估；
一旦位置进入容差，整棵树立刻成功，`FollowPath` 被 `halt`。如果把它放在序列末尾，跟随节点
不会自己返回成功，判定永远轮不到。

第二，`goal_reached_yaw_tol` 写的是 `3.15`，约等于 $\pi$。这不是笔误：规划器以
`use_final_approach_orientation: false` 运行，不会为了末段转向而绕行，若按 0.2 rad 判朝向，
每个到达点都会卡在最后一步。XML 注释里写清了这一点，等价于「按位置到达」。

第三，`RateController` 的 0.25 Hz 限制的是**完成一次**而不是「进入一次」。`ComputePathToPose`
处于 `RUNNING` 时每拍都会被 tick，否则 4 秒间隔加上 3 秒 action 超时，规划结果还没被轮询就
已经超时。这条不变式写在 `rate_controller.cpp` 的注释里，也是它与通用实现的主要差别。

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

树内联值来自 XML，其余来自 `task/conf/navigator.pb.txt`：

| 参数 | 值 | 位置 | 作用 |
|---|---|---|---|
| `number_of_retries` | 3 | XML | 最多三轮恢复 |
| `RateController.hz` | 0.25 | XML | 每 4 秒重规划一次 |
| `GoalReached.goal_reached_tol` | `{goal_reached_tol}` → 0.20 | XML + conf | 位置容差，米 |
| `GoalReached.goal_reached_yaw_tol` | 3.15 | XML | 朝向容差，实际不判 |
| `GoalReached.transform_tolerance` | 1.0 | XML | 查 TF 的容忍时间，秒 |
| `SmoothPath.max_smoothing_duration` | 1.0 | XML | 平滑时间上限，秒 |
| `SmoothPath.check_for_collisions` | true | XML | 平滑后是否做碰撞检查 |
| `FollowPath.max_path_poses` | 2048 | XML | 一次提交给控制器的最大点数 |
| `BackUp.backup_dist` / `backup_speed` / `time_allowance` | 0.55 / 0.20 / 5.0 | XML | 恢复后退 |
| `Spin.spin_dist` / `time_allowance` | 0.6 / 3.0 | XML | 恢复原地转 |
| `default_planner_id` | `far_planner` | conf | 默认规划器 |
| `default_controller_id` | `policy_controller` | conf | 默认控制器 |
| `default_smoother_id` | `simple_smoother` | conf | 默认平滑器 |
| `bt_loop_duration` | 10 ms | conf | 树 tick 周期 |
| `default_server_timeout` | 20000 ms | conf | action 超时 |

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
| 到点后仍继续微调 | 位置容差过小或规划器未收敛 | 提高 `goal_reached_tolerance` |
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
