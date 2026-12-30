# 动作（actions）

覆盖 1 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `actions/nav_actions.proto`

包：`automsgs.actions`。53 个消息、0 个枚举。

(msg-automsgs-actions-navigatetoposeaction)=
### NavigateToPoseAction

完整名 `automsgs.actions.NavigateToPoseAction`；定义于 `actions/nav_actions.proto:26`。

该消息没有字段。

(msg-automsgs-actions-navigatetoposeaction-goal)=
### Goal

完整名 `automsgs.actions.NavigateToPoseAction.Goal`；定义于 `actions/nav_actions.proto:27`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 目标位姿 † |
| 2 | `behavior_tree` | `string` | — | 本次使用的行为树文件 † |

(msg-automsgs-actions-navigatetoposeaction-feedback)=
### Feedback

完整名 `automsgs.actions.NavigateToPoseAction.Feedback`；定义于 `actions/nav_actions.proto:32`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_pose` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 当前位姿 † |
| 2 | `navigation_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 已用时间 † |
| 3 | `estimated_time_remaining` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 预计剩余时间 † |
| 4 | `number_of_recoveries` | `int32` | — | 已执行的恢复次数 † |
| 5 | `distance_remaining` | `float` | — | 剩余距离，米 † |

(msg-automsgs-actions-navigatetoposeaction-result)=
### Result

完整名 `automsgs.actions.NavigateToPoseAction.Result`；定义于 `actions/nav_actions.proto:40`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 2 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-navigatethroughposesaction)=
### NavigateThroughPosesAction

完整名 `automsgs.actions.NavigateThroughPosesAction`；定义于 `actions/nav_actions.proto:46`。

该消息没有字段。

(msg-automsgs-actions-navigatethroughposesaction-goal)=
### Goal

完整名 `automsgs.actions.NavigateThroughPosesAction.Goal`；定义于 `actions/nav_actions.proto:47`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `poses` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | repeated | 依次经过的目标位姿 † |
| 2 | `behavior_tree` | `string` | — | 本次使用的行为树文件 † |

(msg-automsgs-actions-navigatethroughposesaction-feedback)=
### Feedback

完整名 `automsgs.actions.NavigateThroughPosesAction.Feedback`；定义于 `actions/nav_actions.proto:52`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_pose` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 当前位姿 † |
| 2 | `navigation_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 已用时间 † |
| 3 | `estimated_time_remaining` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 预计剩余时间 † |
| 4 | `number_of_recoveries` | `int32` | — | 已执行的恢复次数 † |
| 5 | `distance_remaining` | `float` | — | 剩余距离，米 † |
| 6 | `number_of_poses_remaining` | `int32` | — | 剩余目标数 † |

(msg-automsgs-actions-navigatethroughposesaction-result)=
### Result

完整名 `automsgs.actions.NavigateThroughPosesAction.Result`；定义于 `actions/nav_actions.proto:61`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 2 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-followpathaction)=
### FollowPathAction

完整名 `automsgs.actions.FollowPathAction`；定义于 `actions/nav_actions.proto:67`。

该消息没有字段。

(msg-automsgs-actions-followpathaction-goal)=
### Goal

完整名 `automsgs.actions.FollowPathAction.Goal`；定义于 `actions/nav_actions.proto:68`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 要跟踪的路径 † |
| 2 | `controller_id` | `string` | — | 控制器插件 id † |
| 3 | `goal_checker_id` | `string` | — | 到点检查器 id † |
| 4 | `progress_checker_id` | `string` | — | 进度检查器 id † |
| 5 | `max_linear_speed` | `double` | optional | Optional goal-local caps. Omitted fields preserve controller defaults. Planar speed magnitude, m/s. |
| 6 | `max_angular_speed` | `double` | optional | Absolute yaw rate, rad/s. |
| 7 | `max_lateral_accel` | `double` | optional | Planar speed times yaw rate, m/s². |

(msg-automsgs-actions-followpathaction-feedback)=
### Feedback

完整名 `automsgs.actions.FollowPathAction.Feedback`；定义于 `actions/nav_actions.proto:79`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `distance_to_goal` | `float` | — | 距终点距离，米 † |
| 2 | `speed` | `float` | — | 当前速度，米每秒 † |

(msg-automsgs-actions-followpathaction-result)=
### Result

完整名 `automsgs.actions.FollowPathAction.Result`；定义于 `actions/nav_actions.proto:84`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 2 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-computepathtoposeaction)=
### ComputePathToPoseAction

完整名 `automsgs.actions.ComputePathToPoseAction`；定义于 `actions/nav_actions.proto:90`。

该消息没有字段。

(msg-automsgs-actions-computepathtoposeaction-goal)=
### Goal

完整名 `automsgs.actions.ComputePathToPoseAction.Goal`；定义于 `actions/nav_actions.proto:91`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 目标位姿 † |
| 2 | `start` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 起始位姿 † |
| 3 | `planner_id` | `string` | — | 规划器插件 id † |
| 4 | `use_start` | `bool` | — | 是否使用给定的起点 † |
| 5 | `request_id` | `string` | — | Opaque caller token, echoed by the result and /plan_result. |

(msg-automsgs-actions-computepathtoposeaction-feedback)=
### Feedback

完整名 `automsgs.actions.ComputePathToPoseAction.Feedback`；定义于 `actions/nav_actions.proto:100`。

该消息没有字段。

(msg-automsgs-actions-computepathtoposeaction-result)=
### Result

完整名 `automsgs.actions.ComputePathToPoseAction.Result`；定义于 `actions/nav_actions.proto:102`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 规划出的路径 † |
| 2 | `planning_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 规划耗时 † |
| 3 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 4 | `error_msg` | `string` | — | 错误说明 † |
| 5 | `request_id` | `string` | — | 请求标识 † |

(msg-automsgs-actions-computepaththroughposesaction)=
### ComputePathThroughPosesAction

完整名 `automsgs.actions.ComputePathThroughPosesAction`；定义于 `actions/nav_actions.proto:111`。

该消息没有字段。

(msg-automsgs-actions-computepaththroughposesaction-goal)=
### Goal

完整名 `automsgs.actions.ComputePathThroughPosesAction.Goal`；定义于 `actions/nav_actions.proto:112`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goals` | {ref}`automsgs.msgs.nav_msgs.Goals <msg-automsgs-msgs-nav-msgs-goals>` | — | 依次经过的目标 † |
| 2 | `start` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 起始位姿 † |
| 3 | `planner_id` | `string` | — | 规划器插件 id † |
| 4 | `use_start` | `bool` | — | 是否使用给定的起点 † |
| 5 | `request_id` | `string` | — | Opaque caller token, echoed by the result and /plan_result. |

(msg-automsgs-actions-computepaththroughposesaction-feedback)=
### Feedback

完整名 `automsgs.actions.ComputePathThroughPosesAction.Feedback`；定义于 `actions/nav_actions.proto:121`。

该消息没有字段。

(msg-automsgs-actions-computepaththroughposesaction-result)=
### Result

完整名 `automsgs.actions.ComputePathThroughPosesAction.Result`；定义于 `actions/nav_actions.proto:123`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 规划出的路径 † |
| 2 | `planning_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 规划耗时 † |
| 3 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 4 | `error_msg` | `string` | — | 错误说明 † |
| 5 | `request_id` | `string` | — | 请求标识 † |

(msg-automsgs-actions-smoothpathaction)=
### SmoothPathAction

完整名 `automsgs.actions.SmoothPathAction`；定义于 `actions/nav_actions.proto:132`。

该消息没有字段。

(msg-automsgs-actions-smoothpathaction-goal)=
### Goal

完整名 `automsgs.actions.SmoothPathAction.Goal`；定义于 `actions/nav_actions.proto:133`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 待平滑路径 † |
| 2 | `smoother_id` | `string` | — | 平滑器插件 id † |
| 3 | `max_smoothing_duration` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 平滑时间上限 † |
| 4 | `check_for_collisions` | `bool` | — | 是否检查碰撞 † |
| 5 | `request_id` | `string` | — | Opaque caller token, echoed by the result and /plan_result. |

(msg-automsgs-actions-smoothpathaction-feedback)=
### Feedback

完整名 `automsgs.actions.SmoothPathAction.Feedback`；定义于 `actions/nav_actions.proto:142`。

该消息没有字段。

(msg-automsgs-actions-smoothpathaction-result)=
### Result

完整名 `automsgs.actions.SmoothPathAction.Result`；定义于 `actions/nav_actions.proto:144`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 平滑后的路径 † |
| 2 | `smoothing_duration` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 平滑耗时 † |
| 3 | `was_completed` | `bool` | — | 是否在时限内完成 † |
| 4 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 5 | `error_msg` | `string` | — | 错误说明 † |
| 6 | `request_id` | `string` | — | 请求标识 † |

(msg-automsgs-actions-waypointstatus)=
### WaypointStatus

完整名 `automsgs.actions.WaypointStatus`；定义于 `actions/nav_actions.proto:155`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `waypoint_status` | `uint32` | — | 该航点状态码 † |
| 2 | `waypoint_index` | `uint32` | — | 航点序号 † |
| 3 | `waypoint_pose` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 航点位姿 † |
| 4 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 5 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-followwaypointsaction)=
### FollowWaypointsAction

完整名 `automsgs.actions.FollowWaypointsAction`；定义于 `actions/nav_actions.proto:163`。

该消息没有字段。

(msg-automsgs-actions-followwaypointsaction-goal)=
### Goal

完整名 `automsgs.actions.FollowWaypointsAction.Goal`；定义于 `actions/nav_actions.proto:164`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `number_of_loops` | `uint32` | — | 整体循环次数 † |
| 2 | `goal_index` | `uint32` | — | 起始航点序号 † |
| 3 | `poses` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | repeated | 航点列表 † |

(msg-automsgs-actions-followwaypointsaction-feedback)=
### Feedback

完整名 `automsgs.actions.FollowWaypointsAction.Feedback`；定义于 `actions/nav_actions.proto:170`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_waypoint` | `uint32` | — | 当前航点序号 † |

(msg-automsgs-actions-followwaypointsaction-result)=
### Result

完整名 `automsgs.actions.FollowWaypointsAction.Result`；定义于 `actions/nav_actions.proto:174`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `missed_waypoints` | {ref}`WaypointStatus <msg-automsgs-actions-waypointstatus>` | repeated | 未到达的航点及原因 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-spinaction)=
### SpinAction

完整名 `automsgs.actions.SpinAction`；定义于 `actions/nav_actions.proto:181`。

该消息没有字段。

(msg-automsgs-actions-spinaction-goal)=
### Goal

完整名 `automsgs.actions.SpinAction.Goal`；定义于 `actions/nav_actions.proto:182`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target_yaw` | `float` | — | 目标偏航角，弧度（相对当前） † |
| 2 | `time_allowance` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 允许时长 † |
| 3 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-automsgs-actions-spinaction-feedback)=
### Feedback

完整名 `automsgs.actions.SpinAction.Feedback`；定义于 `actions/nav_actions.proto:188`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `angular_distance_traveled` | `float` | — | 已转过的角度，弧度 † |

(msg-automsgs-actions-spinaction-result)=
### Result

完整名 `automsgs.actions.SpinAction.Result`；定义于 `actions/nav_actions.proto:192`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 总耗时 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-backupaction)=
### BackUpAction

完整名 `automsgs.actions.BackUpAction`；定义于 `actions/nav_actions.proto:199`。

该消息没有字段。

(msg-automsgs-actions-backupaction-goal)=
### Goal

完整名 `automsgs.actions.BackUpAction.Goal`；定义于 `actions/nav_actions.proto:200`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target` | {ref}`automsgs.msgs.geometry_msgs.Point <msg-automsgs-msgs-geometry-msgs-point>` | — | 后退目标点（相对起点） † |
| 2 | `speed` | `float` | — | 后退速度，米每秒 † |
| 3 | `time_allowance` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 允许时长 † |
| 4 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-automsgs-actions-backupaction-feedback)=
### Feedback

完整名 `automsgs.actions.BackUpAction.Feedback`；定义于 `actions/nav_actions.proto:207`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `distance_traveled` | `float` | — | 已后退距离，米 † |

(msg-automsgs-actions-backupaction-result)=
### Result

完整名 `automsgs.actions.BackUpAction.Result`；定义于 `actions/nav_actions.proto:211`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 总耗时 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-driveonheadingaction)=
### DriveOnHeadingAction

完整名 `automsgs.actions.DriveOnHeadingAction`；定义于 `actions/nav_actions.proto:218`。

该消息没有字段。

(msg-automsgs-actions-driveonheadingaction-goal)=
### Goal

完整名 `automsgs.actions.DriveOnHeadingAction.Goal`；定义于 `actions/nav_actions.proto:219`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target` | {ref}`automsgs.msgs.geometry_msgs.Point <msg-automsgs-msgs-geometry-msgs-point>` | — | 前进目标点（相对起点） † |
| 2 | `speed` | `float` | — | 前进速度，米每秒 † |
| 3 | `time_allowance` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 允许时长 † |
| 4 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-automsgs-actions-driveonheadingaction-feedback)=
### Feedback

完整名 `automsgs.actions.DriveOnHeadingAction.Feedback`；定义于 `actions/nav_actions.proto:226`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `distance_traveled` | `float` | — | 已行驶距离，米 † |

(msg-automsgs-actions-driveonheadingaction-result)=
### Result

完整名 `automsgs.actions.DriveOnHeadingAction.Result`；定义于 `actions/nav_actions.proto:230`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 总耗时 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-waitaction)=
### WaitAction

完整名 `automsgs.actions.WaitAction`；定义于 `actions/nav_actions.proto:237`。

该消息没有字段。

(msg-automsgs-actions-waitaction-goal)=
### Goal

完整名 `automsgs.actions.WaitAction.Goal`；定义于 `actions/nav_actions.proto:238`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 等待时长 † |

(msg-automsgs-actions-waitaction-feedback)=
### Feedback

完整名 `automsgs.actions.WaitAction.Feedback`；定义于 `actions/nav_actions.proto:242`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `time_left` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 剩余等待时长 † |

(msg-automsgs-actions-waitaction-result)=
### Result

完整名 `automsgs.actions.WaitAction.Result`；定义于 `actions/nav_actions.proto:246`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 总耗时 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-assistedteleopaction)=
### AssistedTeleopAction

完整名 `automsgs.actions.AssistedTeleopAction`；定义于 `actions/nav_actions.proto:253`。

该消息没有字段。

(msg-automsgs-actions-assistedteleopaction-goal)=
### Goal

完整名 `automsgs.actions.AssistedTeleopAction.Goal`；定义于 `actions/nav_actions.proto:254`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `time_allowance` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 允许时长 † |

(msg-automsgs-actions-assistedteleopaction-feedback)=
### Feedback

完整名 `automsgs.actions.AssistedTeleopAction.Feedback`；定义于 `actions/nav_actions.proto:258`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_teleop_duration` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 本次遥操已持续时长 † |

(msg-automsgs-actions-assistedteleopaction-result)=
### Result

完整名 `automsgs.actions.AssistedTeleopAction.Result`；定义于 `actions/nav_actions.proto:262`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 总耗时 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-dummybehavioraction)=
### DummyBehaviorAction

完整名 `automsgs.actions.DummyBehaviorAction`；定义于 `actions/nav_actions.proto:269`。

该消息没有字段。

(msg-automsgs-actions-dummybehavioraction-goal)=
### Goal

完整名 `automsgs.actions.DummyBehaviorAction.Goal`；定义于 `actions/nav_actions.proto:270`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `command` | `string` | — | 透传的命令字符串 † |

(msg-automsgs-actions-dummybehavioraction-result)=
### Result

完整名 `automsgs.actions.DummyBehaviorAction.Result`；定义于 `actions/nav_actions.proto:274`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 总耗时 † |
| 2 | `error_code` | {ref}`automsgs.msgs.status_msgs.StatusCode <msg-automsgs-msgs-status-msgs-statuscode>` | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-correlatedplan)=
### CorrelatedPlan

完整名 `automsgs.actions.CorrelatedPlan`；定义于 `actions/nav_actions.proto:283`。

/plan remains a visualization topic. Execution consumes only a token-matched envelope or its action result; wall-clock proximity does not associate goals.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request_id` | `string` | — | 请求标识 † |
| 2 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 与请求对应的路径 † |
