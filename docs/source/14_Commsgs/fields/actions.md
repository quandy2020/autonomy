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
| 1 | `pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标位姿 † |
| 2 | `behavior_tree` | `string` | — | 本次使用的行为树文件 † |

(msg-automsgs-actions-navigatetoposeaction-feedback)=
### Feedback

完整名 `automsgs.actions.NavigateToPoseAction.Feedback`；定义于 `actions/nav_actions.proto:32`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 当前位姿 † |
| 2 | `navigation_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 已用时间 † |
| 3 | `estimated_time_remaining` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 预计剩余时间 † |
| 4 | `number_of_recoveries` | `int32` | — | 已执行的恢复次数 † |
| 5 | `distance_remaining` | `float` | — | 剩余距离，米 † |

(msg-automsgs-actions-navigatetoposeaction-result)=
### Result

完整名 `automsgs.actions.NavigateToPoseAction.Result`；定义于 `actions/nav_actions.proto:40`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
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
| 1 | `poses` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | 依次经过的目标位姿 † |
| 2 | `behavior_tree` | `string` | — | 本次使用的行为树文件 † |

(msg-automsgs-actions-navigatethroughposesaction-feedback)=
### Feedback

完整名 `automsgs.actions.NavigateThroughPosesAction.Feedback`；定义于 `actions/nav_actions.proto:52`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 当前位姿 † |
| 2 | `navigation_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 已用时间 † |
| 3 | `estimated_time_remaining` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 预计剩余时间 † |
| 4 | `number_of_recoveries` | `int32` | — | 已执行的恢复次数 † |
| 5 | `distance_remaining` | `float` | — | 剩余距离，米 † |
| 6 | `number_of_poses_remaining` | `int32` | — | 剩余目标数 † |

(msg-automsgs-actions-navigatethroughposesaction-result)=
### Result

完整名 `automsgs.actions.NavigateThroughPosesAction.Result`；定义于 `actions/nav_actions.proto:61`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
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
| 1 | `path` | [`automsgs.msgs.nav_msgs.Path`](map.md#msg-automsgs-msgs-nav-msgs-path) | — | 要跟踪的路径 † |
| 2 | `controller_id` | `string` | — | 控制器插件 id † |
| 3 | `goal_checker_id` | `string` | — | 到点检查器 id † |
| 4 | `progress_checker_id` | `string` | — | 进度检查器 id † |

(msg-automsgs-actions-followpathaction-feedback)=
### Feedback

完整名 `automsgs.actions.FollowPathAction.Feedback`；定义于 `actions/nav_actions.proto:75`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `distance_to_goal` | `float` | — | 距终点距离，米 † |
| 2 | `speed` | `float` | — | 当前速度，米每秒 † |

(msg-automsgs-actions-followpathaction-result)=
### Result

完整名 `automsgs.actions.FollowPathAction.Result`；定义于 `actions/nav_actions.proto:80`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 2 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-computepathtoposeaction)=
### ComputePathToPoseAction

完整名 `automsgs.actions.ComputePathToPoseAction`；定义于 `actions/nav_actions.proto:86`。

该消息没有字段。

(msg-automsgs-actions-computepathtoposeaction-goal)=
### Goal

完整名 `automsgs.actions.ComputePathToPoseAction.Goal`；定义于 `actions/nav_actions.proto:87`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标位姿 † |
| 2 | `start` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 起始位姿 † |
| 3 | `planner_id` | `string` | — | 规划器插件 id † |
| 4 | `use_start` | `bool` | — | 是否使用给定的起点 † |
| 5 | `request_id` | `string` | — | Opaque caller token, echoed by the result and /plan_result. |

(msg-automsgs-actions-computepathtoposeaction-feedback)=
### Feedback

完整名 `automsgs.actions.ComputePathToPoseAction.Feedback`；定义于 `actions/nav_actions.proto:96`。

该消息没有字段。

(msg-automsgs-actions-computepathtoposeaction-result)=
### Result

完整名 `automsgs.actions.ComputePathToPoseAction.Result`；定义于 `actions/nav_actions.proto:98`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | [`automsgs.msgs.nav_msgs.Path`](map.md#msg-automsgs-msgs-nav-msgs-path) | — | 规划出的路径 † |
| 2 | `planning_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 规划耗时 † |
| 3 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 4 | `error_msg` | `string` | — | 错误说明 † |
| 5 | `request_id` | `string` | — | 请求标识 † |

(msg-automsgs-actions-computepaththroughposesaction)=
### ComputePathThroughPosesAction

完整名 `automsgs.actions.ComputePathThroughPosesAction`；定义于 `actions/nav_actions.proto:107`。

该消息没有字段。

(msg-automsgs-actions-computepaththroughposesaction-goal)=
### Goal

完整名 `automsgs.actions.ComputePathThroughPosesAction.Goal`；定义于 `actions/nav_actions.proto:108`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goals` | [`automsgs.msgs.nav_msgs.Goals`](map.md#msg-automsgs-msgs-nav-msgs-goals) | — | 依次经过的目标 † |
| 2 | `start` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 起始位姿 † |
| 3 | `planner_id` | `string` | — | 规划器插件 id † |
| 4 | `use_start` | `bool` | — | 是否使用给定的起点 † |
| 5 | `request_id` | `string` | — | Opaque caller token, echoed by the result and /plan_result. |

(msg-automsgs-actions-computepaththroughposesaction-feedback)=
### Feedback

完整名 `automsgs.actions.ComputePathThroughPosesAction.Feedback`；定义于 `actions/nav_actions.proto:117`。

该消息没有字段。

(msg-automsgs-actions-computepaththroughposesaction-result)=
### Result

完整名 `automsgs.actions.ComputePathThroughPosesAction.Result`；定义于 `actions/nav_actions.proto:119`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | [`automsgs.msgs.nav_msgs.Path`](map.md#msg-automsgs-msgs-nav-msgs-path) | — | 规划出的路径 † |
| 2 | `planning_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 规划耗时 † |
| 3 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 4 | `error_msg` | `string` | — | 错误说明 † |
| 5 | `request_id` | `string` | — | 请求标识 † |

(msg-automsgs-actions-smoothpathaction)=
### SmoothPathAction

完整名 `automsgs.actions.SmoothPathAction`；定义于 `actions/nav_actions.proto:128`。

该消息没有字段。

(msg-automsgs-actions-smoothpathaction-goal)=
### Goal

完整名 `automsgs.actions.SmoothPathAction.Goal`；定义于 `actions/nav_actions.proto:129`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | [`automsgs.msgs.nav_msgs.Path`](map.md#msg-automsgs-msgs-nav-msgs-path) | — | 待平滑路径 † |
| 2 | `smoother_id` | `string` | — | 平滑器插件 id † |
| 3 | `max_smoothing_duration` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 平滑时间上限 † |
| 4 | `check_for_collisions` | `bool` | — | 是否检查碰撞 † |
| 5 | `request_id` | `string` | — | Opaque caller token, echoed by the result and /plan_result. |

(msg-automsgs-actions-smoothpathaction-feedback)=
### Feedback

完整名 `automsgs.actions.SmoothPathAction.Feedback`；定义于 `actions/nav_actions.proto:138`。

该消息没有字段。

(msg-automsgs-actions-smoothpathaction-result)=
### Result

完整名 `automsgs.actions.SmoothPathAction.Result`；定义于 `actions/nav_actions.proto:140`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | [`automsgs.msgs.nav_msgs.Path`](map.md#msg-automsgs-msgs-nav-msgs-path) | — | 平滑后的路径 † |
| 2 | `smoothing_duration` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 平滑耗时 † |
| 3 | `was_completed` | `bool` | — | 是否在时限内完成 † |
| 4 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 5 | `error_msg` | `string` | — | 错误说明 † |
| 6 | `request_id` | `string` | — | 请求标识 † |

(msg-automsgs-actions-waypointstatus)=
### WaypointStatus

完整名 `automsgs.actions.WaypointStatus`；定义于 `actions/nav_actions.proto:151`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `waypoint_status` | `uint32` | — | 该航点状态码 † |
| 2 | `waypoint_index` | `uint32` | — | 航点序号 † |
| 3 | `waypoint_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 航点位姿 † |
| 4 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 5 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-followwaypointsaction)=
### FollowWaypointsAction

完整名 `automsgs.actions.FollowWaypointsAction`；定义于 `actions/nav_actions.proto:159`。

该消息没有字段。

(msg-automsgs-actions-followwaypointsaction-goal)=
### Goal

完整名 `automsgs.actions.FollowWaypointsAction.Goal`；定义于 `actions/nav_actions.proto:160`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `number_of_loops` | `uint32` | — | 整体循环次数 † |
| 2 | `goal_index` | `uint32` | — | 起始航点序号 † |
| 3 | `poses` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | 航点列表 † |

(msg-automsgs-actions-followwaypointsaction-feedback)=
### Feedback

完整名 `automsgs.actions.FollowWaypointsAction.Feedback`；定义于 `actions/nav_actions.proto:166`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_waypoint` | `uint32` | — | 当前航点序号 † |

(msg-automsgs-actions-followwaypointsaction-result)=
### Result

完整名 `automsgs.actions.FollowWaypointsAction.Result`；定义于 `actions/nav_actions.proto:170`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `missed_waypoints` | [`WaypointStatus`](actions.md#msg-automsgs-actions-waypointstatus) | repeated | 未到达的航点及原因 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-spinaction)=
### SpinAction

完整名 `automsgs.actions.SpinAction`；定义于 `actions/nav_actions.proto:177`。

该消息没有字段。

(msg-automsgs-actions-spinaction-goal)=
### Goal

完整名 `automsgs.actions.SpinAction.Goal`；定义于 `actions/nav_actions.proto:178`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target_yaw` | `float` | — | 目标偏航角，弧度（相对当前） † |
| 2 | `time_allowance` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 允许时长 † |
| 3 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-automsgs-actions-spinaction-feedback)=
### Feedback

完整名 `automsgs.actions.SpinAction.Feedback`；定义于 `actions/nav_actions.proto:184`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `angular_distance_traveled` | `float` | — | 已转过的角度，弧度 † |

(msg-automsgs-actions-spinaction-result)=
### Result

完整名 `automsgs.actions.SpinAction.Result`；定义于 `actions/nav_actions.proto:188`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 总耗时 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-backupaction)=
### BackUpAction

完整名 `automsgs.actions.BackUpAction`；定义于 `actions/nav_actions.proto:195`。

该消息没有字段。

(msg-automsgs-actions-backupaction-goal)=
### Goal

完整名 `automsgs.actions.BackUpAction.Goal`；定义于 `actions/nav_actions.proto:196`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 后退目标点（相对起点） † |
| 2 | `speed` | `float` | — | 后退速度，米每秒 † |
| 3 | `time_allowance` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 允许时长 † |
| 4 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-automsgs-actions-backupaction-feedback)=
### Feedback

完整名 `automsgs.actions.BackUpAction.Feedback`；定义于 `actions/nav_actions.proto:203`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `distance_traveled` | `float` | — | 已后退距离，米 † |

(msg-automsgs-actions-backupaction-result)=
### Result

完整名 `automsgs.actions.BackUpAction.Result`；定义于 `actions/nav_actions.proto:207`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 总耗时 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-driveonheadingaction)=
### DriveOnHeadingAction

完整名 `automsgs.actions.DriveOnHeadingAction`；定义于 `actions/nav_actions.proto:214`。

该消息没有字段。

(msg-automsgs-actions-driveonheadingaction-goal)=
### Goal

完整名 `automsgs.actions.DriveOnHeadingAction.Goal`；定义于 `actions/nav_actions.proto:215`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 前进目标点（相对起点） † |
| 2 | `speed` | `float` | — | 前进速度，米每秒 † |
| 3 | `time_allowance` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 允许时长 † |
| 4 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-automsgs-actions-driveonheadingaction-feedback)=
### Feedback

完整名 `automsgs.actions.DriveOnHeadingAction.Feedback`；定义于 `actions/nav_actions.proto:222`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `distance_traveled` | `float` | — | 已行驶距离，米 † |

(msg-automsgs-actions-driveonheadingaction-result)=
### Result

完整名 `automsgs.actions.DriveOnHeadingAction.Result`；定义于 `actions/nav_actions.proto:226`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 总耗时 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-waitaction)=
### WaitAction

完整名 `automsgs.actions.WaitAction`；定义于 `actions/nav_actions.proto:233`。

该消息没有字段。

(msg-automsgs-actions-waitaction-goal)=
### Goal

完整名 `automsgs.actions.WaitAction.Goal`；定义于 `actions/nav_actions.proto:234`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 等待时长 † |

(msg-automsgs-actions-waitaction-feedback)=
### Feedback

完整名 `automsgs.actions.WaitAction.Feedback`；定义于 `actions/nav_actions.proto:238`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `time_left` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 剩余等待时长 † |

(msg-automsgs-actions-waitaction-result)=
### Result

完整名 `automsgs.actions.WaitAction.Result`；定义于 `actions/nav_actions.proto:242`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 总耗时 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-assistedteleopaction)=
### AssistedTeleopAction

完整名 `automsgs.actions.AssistedTeleopAction`；定义于 `actions/nav_actions.proto:249`。

该消息没有字段。

(msg-automsgs-actions-assistedteleopaction-goal)=
### Goal

完整名 `automsgs.actions.AssistedTeleopAction.Goal`；定义于 `actions/nav_actions.proto:250`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `time_allowance` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 允许时长 † |

(msg-automsgs-actions-assistedteleopaction-feedback)=
### Feedback

完整名 `automsgs.actions.AssistedTeleopAction.Feedback`；定义于 `actions/nav_actions.proto:254`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_teleop_duration` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 本次遥操已持续时长 † |

(msg-automsgs-actions-assistedteleopaction-result)=
### Result

完整名 `automsgs.actions.AssistedTeleopAction.Result`；定义于 `actions/nav_actions.proto:258`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 总耗时 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-dummybehavioraction)=
### DummyBehaviorAction

完整名 `automsgs.actions.DummyBehaviorAction`；定义于 `actions/nav_actions.proto:265`。

该消息没有字段。

(msg-automsgs-actions-dummybehavioraction-goal)=
### Goal

完整名 `automsgs.actions.DummyBehaviorAction.Goal`；定义于 `actions/nav_actions.proto:266`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `command` | `string` | — | 透传的命令字符串 † |

(msg-automsgs-actions-dummybehavioraction-result)=
### Result

完整名 `automsgs.actions.DummyBehaviorAction.Result`；定义于 `actions/nav_actions.proto:270`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `total_elapsed_time` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 总耗时 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `error_msg` | `string` | — | 错误说明 † |

(msg-automsgs-actions-correlatedplan)=
### CorrelatedPlan

完整名 `automsgs.actions.CorrelatedPlan`；定义于 `actions/nav_actions.proto:279`。

/plan remains a visualization topic. Execution consumes only a token-matched envelope or its action result; wall-clock proximity does not associate goals.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request_id` | `string` | — | 请求标识 † |
| 2 | `path` | [`automsgs.msgs.nav_msgs.Path`](map.md#msg-automsgs-msgs-nav-msgs-path) | — | 与请求对应的路径 † |

## 小结

本页共 53 个消息、0 个枚举（0 个枚举值）、109 个字段；3 个字段在 proto 里有注释，另有 106 个字段的说明来自 notes 登记，合计 109 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
