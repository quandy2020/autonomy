# 插件节点

树是骨架，节点是实现。本仓库在 `task/navigation/plugins/` 下提供 13 个动作类与 6 个条件类，
注册成 18 个动作名与 9 个条件名。XML 里写的是**注册名**，与类名并不总是一一对应：一个类可能
注册两三个名字，也有一个文件里注册三个类。本页给出完整清单、端口与新增节点的步骤。

![类名与注册名的对照](images/fig_bt_plugins.png)

左边是动作、右边是条件。蓝色/青色是主名，灰色是保留给旧树文件的别名。看这张图只需要记住：
改注册名会立刻打断既有 XML，改类名不会。

## 问题与适用场景

节点把「调用一个 action 服务」包装成「返回三态的一次 tick」。这层包装要处理四件事：把黑板
上的参数转成 goal、发起并跟踪异步调用、在取消时撤销远端目标、把错误码写回黑板。四件事每
个节点都要做一遍，所以都继承同一组基类，只覆写差异部分。

| 场景 | 结论 | 理由 |
|---|---|---|
| 调用规划/控制/平滑 | 用现成节点 | 端口已对齐，无需改代码 |
| 需要新的动作语义 | 写新节点 | 见下文「新增节点」 |
| 只改参数 | 改 XML | 不必编译 |
| 需要同步计算 | 用条件节点 | 条件瞬时返回，不跨拍 |

## 动作节点

| 标签 | 作用 | 主要端口 |
|---|---|---|
| `FollowPath` | 跟踪一条路径 | `path`、`controller_id`、`max_path_poses`、`path_revision` |
| `ComputePathToPose` | 单目标全局规划 | `goal`、`path`、`planner_id`、`max_path_reuse_age`、`path_revision` |
| `ComputePathThroughPoses` | 多目标依次规划 | `goals`、`path`、`planner_id`、`max_path_reuse_age` |
| `SmoothPath` | 路径平滑 | `unsmoothed_path`、`smoothed_path`、`smoother_id`、`max_smoothing_duration`、`check_for_collisions` |
| `BackUp` | 后退指定距离 | `backup_dist`、`backup_speed`、`time_allowance`、`is_recovery` |
| `Spin` | 原地旋转指定角度 | `spin_dist`、`time_allowance`、`is_recovery` |
| `DriveOnHeading` | 沿当前朝向直行 | `dist_to_travel`、`speed`、`time_allowance` |
| `Wait` | 原地等待 | `wait_duration` |
| `ClearEntireCostmap` | 清空代价地图 | `service_name` |
| `CancelControl` | 撤销当前控制目标 | 无 |
| `RemovePassedGoals` | 剔除已通过的航点 | `input_goals`、`output_goals`、`radius`、`along_track` |
| `RemoveInCollisionGoals` | 剔除落在障碍上的航点 | `input_goals`、`output_goals`、`cost_threshold` |
| `PlannerSelector` | 选择规划器 | `selected_planner`、`default_planner`、`planner_selector` |
| `ControllerSelector` | 选择控制器 | `selected_controller`、`default_controller`、`controller_selector` |
| `SmootherSelector` | 选择平滑器 | `selected_smoother`、`default_smoother`、`smoother_selector` |

三个 `*Selector` 在同一个源文件里注册，端口名呈 `selected_*` / `default_*` / `*_selector`（话题名）
三件套。它们返回 `SUCCESS` 而非 `RUNNING`，因为「选定一个插件」是瞬时动作。

`ComputePathToPose` 与 `ComputePathThroughPoses` 各注册了两个名字（`PlanPath` / `ComputePathToPose`、
`PlanPoses` / `ComputePathThroughPoses`），保留旧名是为了兼容既有树文件。

`max_path_reuse_age` 是一个容易被忽略的端口：它允许在指定时长内复用上一次的路径，避免
0.25 Hz 的重规划把一条本来仍然有效的路径反复重算。单位是秒，默认由 XML 决定；设为 0 即禁用复用。

## 条件节点

| 标签 | 判定 | 端口 |
|---|---|---|
| `GoalReached` | 位置（与可选朝向）是否进入容差 | `goal`、`goal_reached_tol`、`goal_reached_yaw_tol`、`goal_mode`、`allow_alternative_completion`、`transform_tolerance` |
| `InitialPoseReceived` | 是否已收到初始位姿 | 无 |
| `TransformAvailable` | `parent → child` 的 TF 是否存在 | `parent`、`child` |
| `PathValid`（别名 `IsPathValid`） | 路径上最大代价是否低于阈值 | `path`、`max_cost`、`consider_unknown_as_obstacle` |
| `PoseReady` | 定位是否可规划 | 无 |
| `ServersReady` | 规划/控制/平滑三个服务是否就绪 | 无 |
| `TransformValid` | `parent → child` 的变换是否可用且未过期 | `parent`、`child` |
| `TimeExpired` | 是否已过指定时长 | `seconds` |

### 端口名以代码为准

两份 `*_tree_nodes.xml` 是给编辑器用的模型，不是运行时校验依据。
真正定义端口的是节点类的 `providedPorts()`，模型文件已经落后于代码：

| 节点 | 代码里有、模型里没有 |
|---|---|
| `GoalReached` | `transform_tolerance`（默认 0.1 s） |
| `FollowPath` | `max_path_poses`（默认 2048） |

按模型文件填端口，这两个会被编辑器当成未知端口；反过来，照着代码写又不会得到
补全提示。新增端口时两边都要改：先改 `providedPorts()`，再同步模型文件，
否则下一个人在得到提示之前会先撞上一次报错。
### `PathValid` 的三条容错

这个条件调用 `PlannerServer::IsPathValid`，它比「逐点查代价」多三个行为，都不写在接口上：

| 行为 | 条件 | 后果 |
|---|---|---|
| 跳过起点障碍块 | 点距车体小于 1.0 m | 这一段不参与判定，避免起步位姿附近的占据直接否决 |
| 未知格可配 | `consider_unknown_as_obstacle` 为假时当自由 | 默认树传 `false`，未知区不会让路径失效 |
| 定位不可用时放行 | `getRobotPose` 失败 | 直接返回 `true`，不做任何检查 |

第一条与 NavFn 里的「起点强制自由」对应：两边都不希望机器人自己身体占满的格子
把本来合法的剩余路径直接否掉。第三条是失败开放：定位没好时
它不会拦住任务，而是让后续节点去发现问题。
`RemovePassedGoals` 还有 `along_track`（默认 0.35 m），含义是「沿路径方向已越过该距离即算通过」。
只用 `radius` 会在绕行时误删尚未到达的航点。

### 注册名的来历

| 类 | 主名 | 别名 | 别名为什么在 |
|---|---|---|---|
| `ComputePathAction` | `ComputePathToPose` | `PlanPath` | Nav2 旧树的写法 |
| `ComputePathThroughPosesAction` | `ComputePathThroughPoses` | `PlanPoses` | 同上 |
| `ClearCostmapAction` | `ClearEntireCostmap` | `ClearCostmap` | 短名，便于手写 |
| `PathValidCondition` | `PathValid` | `IsPathValid` | Nav2 命名 |

默认树 `navigate_to_pose.xml` 用的是主名：`ComputePathToPose`、`ClearEntireCostmap`、
`GoalReached`、`FollowPath`、`SmoothPath`、`BackUp`、`Spin`。

条件节点必须是纯函数：同一拍里 tick 两次与一次结果相同。它们不发起异步调用，也不写黑板。
`GoalReached` 的 `goal_mode` 与 `allow_alternative_completion` 让它能表达「按位置到达」与
「允许提前判定完成」两种语义，导航树里用的是前者。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  BB[(Blackboard)] --> N[BT Node]
  N -->|goal 字段| AC[autolink action client]
  AC -->|feedback| ST[节点内部状态]
  AC -->|result| N
  N -->|error_code_id / error_msg| BB
  N -->|SUCCESS / FAILURE / RUNNING| T[父节点]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class BB,N,T process
  class ST data
  class AC external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

节点内部的状态只有三种：首次 tick 时发目标、后续 tick 轮询结果、取消时撤目标。三态映射到行为树
的返回值：

| 内部状态 | 返回值 |
|---|---|
| 目标已发出，结果未到 | `RUNNING` |
| 结果为成功 | `SUCCESS` |
| 结果为失败 / 被取消 / 超时 | `FAILURE` |

`RUNNING` 是关键：它让父节点（`PipelineSequence`）继续重 tick 前缀，从而让 `RateController`
有机会在跟随期间再次放行规划。若节点在发目标后立刻返回 `SUCCESS`，整棵树就会提前结束。

## 新增节点

三步，缺一不可：

1. 在 `task/navigation/plugins/action/`（或 `condition/`）新建 `.cpp`，继承 `BtActionNode`
   或同步动作基类，覆写 `providedPorts()` 与回调。
2. 文件末尾用 `BT_REGISTER_NODES(factory) { factory.registerNodeType<T>("标签名"); }` 注册。
3. 在 `navigator.pb.txt` 的 `plugin_lib_names` 里加上库名，命名约定
   `autonomy_behavior_tree_action_<文件名 snake_case>`。

第 3 步最容易漏。漏掉时现象是建树失败并打印 `Node not found: <标签名>`，而不是运行时出错。

节点的构造函数里不要做重活。行为树在 `Configure` 阶段就把所有注册类型实例化信息准备好，
每个 tick 只创建一次实例；构造慢会拖慢任务启动，但不影响稳态。

## 参数

端口默认值以代码为准，下表是树里最常显式覆盖的几个：

| 端口 | 节点默认 | 调小 | 调大 |
|---|---|---|---|
| `BackUp.backup_dist` | 0.30 m | 退不出障碍 | 退得太远，浪费节拍 |
| `BackUp.time_allowance` | 10.0 s | 没退完就判失败 | 卡住时等太久 |
| `Spin.spin_dist` | 1.57 rad | 扫不到新视野 | 转太多影响航向估计 |
| `Wait.wait_duration` | 1.0 s | 条件还没恢复 | 空等 |
| `TimeExpired.seconds` | 0 | 立即超时 | 超时形同虚设 |
| `RemovePassedGoals.radius` | 0.6 m | 已通过的航点没剔除 | 提前剔除还没到的航点 |
| `PathValid.max_cost` | 253 | 代价 ≥ 阈值即判无效 | 调到 254 即容忍内切膨胀圈 |

这一列是节点自己写在 `BT::InputPort` 里的默认值，只有树没传时才生效。
实际发布的树覆盖了其中两项，两个数字都真，但含义不同：

| 端口 | 节点默认 | `navigate_to_pose.xml` 里的值 |
|---|---|---|
| `BackUp.backup_dist` | 0.30 m | 0.55 m |
| `Spin.spin_dist` | 1.57 rad | 0.6 rad |

末一行差距最大：节点默认转半圈，而默认树只转 0.6 rad。
按节点默认估算恢复时长会偏大，按树里的值才对。

## 使用指南

在树里引用节点只需写标签名与端口：

```xml
<BackUp backup_dist="0.55" backup_speed="0.20" time_allowance="5.0"
        disable_collision_checks="true" is_recovery="true"/>
<ClearEntireCostmap service_name="/global_costmap/clear_entirely_global_costmap"/>
<Spin spin_dist="0.6" time_allowance="3.0" disable_collision_checks="true"/>
```

`is_recovery="true"` 的作用是让节点在状态日志里被标记为恢复动作，便于统计「一次任务里退了几次」。

`disable_collision_checks` 在本仓库里只是 XML 兼容端口，源码注释写明 `XML compatibility; unused`：
它会被解析但不起作用，碰撞校验仍由控制端与命令门控负责。写树时保留它是为了与既有树文件一致，
不要指望它能关掉碰撞检查。

排查节点问题时先看错误码：每个动作节点都会把 `error_code_id` 与 `error_msg` 写回黑板，
它们对应 `ControllerResultCode` 一类的枚举，比日志里的自然语言更准。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `Node not found: X` | 插件库未加载 | 检查 `plugin_lib_names` |
| 动作立即失败 | 目标前置条件不满足（无定位、无地图） | 看 `error_code_id` |
| 动作永远 `RUNNING` | 远端目标未被处理 | 检查对应服务端是否在线 |
| 取消后节点仍返回 `SUCCESS` | 节点未实现取消路径 | 覆写取消回调，撤远端目标 |
| 恢复动作本身失败 | 起点本身就在膨胀区内 | 先清代价地图，再看命令门控 |
| 航点被提前剔除 | 只设 `radius` 未设 `along_track` | 同时给两个值 |

## 小结

13 个动作类与 6 个条件类（18 + 9 个注册名）覆盖了导航树的全部叶子。写节点只需关心三态映射、黑板端口与错误码回写；
接入只需记得在 `plugin_lib_names` 里登记库名。条件节点保持纯函数、动作节点保持跨拍，是两条
最基本的要求。

## 延伸阅读

- 控制节点语义：[行为树算法](02_bt_algorithms.md)
- 运行循环：[行为树引擎](03_bt_engine.md)
- 树里怎么用这些节点：[单点导航树](04_navigate_to_pose.md)

接下来读：[导航编排综述](06_survey.md)。
