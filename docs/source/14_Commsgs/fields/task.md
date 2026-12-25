# 任务参数（task）

覆盖 13 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `task/charging.proto`

包：`autonomy.task.proto`。9 个消息、3 个枚举。

(msg-autonomy-task-proto-charginggoal)=
### ChargingGoal

完整名 `autonomy.task.proto.ChargingGoal`；定义于 `task/charging.proto:63`。

回充任务目标：对接或退桩，二选一由 command 决定。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`DockCommand`](task.md#msg-autonomy-task-proto-dockcommand) | — | 回充命令枚举 † |
| 3 | `max_search_radius` | `float` | — | 找不到桩时的最大搜索半径，米 † |
| 4 | `max_retry_count` | `int32` | — | 失败重试次数上限 † |
| 5 | `dock_station_id` | `string` | oneof:dock_target | 目标充电桩标识 † |
| 6 | `dock_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | oneof:dock_target | 已知桩位姿；没有标识时直接用 † |
| 7 | `use_dock_id` | `bool` | — | OpenNav DockRobot fields (optional; inferred from dock_target when unset). |
| 8 | `dock_type` | `string` | — | 桩类型，决定用哪个对接插件 † |
| 9 | `max_staging_time` | `float` | — | 预备段最长耗时，秒 † |
| 10 | `navigate_to_staging_pose` | `bool` | optional | 是否先导航到预备位 † |
| 11 | `max_undocking_time` | `float` | — | 退桩超时，秒 † |
| 12 | `battery_target_percent` | `float` | optional | 0-100. Unset: auto-recharge uses resume_percent; manual OpenNav uses 0 (succeed when charge current starts). |

(msg-autonomy-task-proto-chargingfeedback)=
### ChargingFeedback

完整名 `autonomy.task.proto.ChargingFeedback`；定义于 `task/charging.proto:83`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`DockStatus`](task.md#msg-autonomy-task-proto-dockstatus) | — | 对接状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `battery_percent` | `float` | — | 电量百分比 † |
| 4 | `dock_station_id` | `string` | — | 当前桩标识 † |
| 5 | `phase` | [`DockPhase`](task.md#msg-autonomy-task-proto-dockphase) | — | 对接阶段枚举 † |
| 6 | `num_retries` | `int32` | — | 已重试次数 † |
| 7 | `docking_time_sec` | `float` | — | 本次对接已耗时，秒 † |
| 8 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 9 | `auto_recharge_enabled` | `bool` | — | 自动回充是否开启 † |

(msg-autonomy-task-proto-chargingresult)=
### ChargingResult

完整名 `autonomy.task.proto.ChargingResult`；定义于 `task/charging.proto:95`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`DockStatus`](task.md#msg-autonomy-task-proto-dockstatus) | — | 终态状态 † |
| 3 | `battery_percent` | `float` | — | 结束时电量百分比 † |
| 4 | `num_retries` | `int32` | — | 总重试次数 † |
| 5 | `success` | `bool` | — | 是否成功 † |
| 6 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |

(msg-autonomy-task-proto-simplechargingdockoptions)=
### SimpleChargingDockOptions

完整名 `autonomy.task.proto.SimpleChargingDockOptions`；定义于 `task/charging.proto:104`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `use_battery_status` | `bool` | optional | OpenNav defaults: use_battery_status=true, translation_x=-0.20, pitch=1.57, roll=-1.57, staging_x_offset=-0.7. optional so 0 is valid. |
| 2 | `use_external_detection_pose` | `bool` | — | 是否使用外部检测给出的桩位姿 † |
| 3 | `external_detection_timeout` | `double` | — | 外部检测有效期，秒 † |
| 4 | `external_detection_translation_x` | `double` | optional | 外部桩位相对标定值的 x 修正，米 † |
| 5 | `external_detection_translation_y` | `double` | — | 外部桩位相对标定值的 y 修正，米 † |
| 6 | `external_detection_rotation_yaw` | `double` | — | 外部桩位的 yaw 修正，弧度 † |
| 7 | `external_detection_rotation_pitch` | `double` | optional | 外部桩位的 pitch 修正，弧度 † |
| 8 | `external_detection_rotation_roll` | `double` | optional | 外部桩位的 roll 修正，弧度 † |
| 9 | `filter_coef` | `double` | — | 桩位姿低通系数，越小越平滑；非正值回落到 0.1 † |
| 10 | `charging_threshold` | `double` | — | 判定正在充电的电流阈值，安；缺省 0.5 † |
| 11 | `use_stall_detection` | `bool` | — | 是否用关节堵转判定已接触 † |
| 12 | `stall_joint_names` | `string` | repeated | 参与堵转检测的关节名 † |
| 13 | `stall_velocity_threshold` | `double` | — | 堵转判定的速度阈值 † |
| 14 | `stall_effort_threshold` | `double` | — | 堵转判定的力矩阈值 † |
| 15 | `docking_threshold` | `double` | — | 判定对接完成的距离阈值，米；缺省 0.05 † |
| 16 | `staging_x_offset` | `double` | optional | 预备位相对桩的前向偏移，米 † |
| 17 | `staging_yaw_offset` | `double` | — | 预备位朝向偏移，弧度 † |
| 18 | `detected_dock_pose_topic` | `string` | — | 外部桩位姿通道 † |
| 19 | `battery_state_topic` | `string` | — | 电池状态通道 † |
| 20 | `joint_states_topic` | `string` | — | 关节状态通道 † |

(msg-autonomy-task-proto-dockpluginspec)=
### DockPluginSpec

完整名 `autonomy.task.proto.DockPluginSpec`；定义于 `task/charging.proto:129`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 插件实例名 † |
| 2 | `type` | `string` | — | 插件类型 † |
| 3 | `simple` | [`SimpleChargingDockOptions`](task.md#msg-autonomy-task-proto-simplechargingdockoptions) | — | 简单对接插件的参数 † |

(msg-autonomy-task-proto-dockinstance)=
### DockInstance

完整名 `autonomy.task.proto.DockInstance`；定义于 `task/charging.proto:135`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 桩名 † |
| 2 | `type` | `string` | — | 桩类型 † |
| 3 | `frame` | `string` | — | 桩位姿所在坐标系 † |
| 4 | `x` | `double` | — | 桩 x 坐标，米 † |
| 5 | `y` | `double` | — | 桩 y 坐标，米 † |
| 6 | `yaw` | `double` | — | 桩朝向，弧度 † |
| 7 | `id` | `string` | — | 桩标识 † |

(msg-autonomy-task-proto-dockcontrolleroptions)=
### DockControllerOptions

完整名 `autonomy.task.proto.DockControllerOptions`；定义于 `task/charging.proto:145`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `k_phi` | `double` | — | 对接控制律的 phi 增益 † |
| 2 | `k_delta` | `double` | — | 对接控制律的 delta 增益 † |
| 3 | `beta` | `double` | — | 曲率减速系数 † |
| 4 | `lambda` | `double` | — | 曲率减速指数 † |
| 5 | `v_linear_min` | `double` | — | 线速度下限，米每秒 † |
| 6 | `v_linear_max` | `double` | — | 线速度上限，米每秒 † |
| 7 | `v_angular_max` | `double` | — | 角速度上限，弧度每秒 † |
| 8 | `slowdown_radius` | `double` | — | 进入该半径开始线性降速，米 † |
| 9 | `deceleration_max` | `double` | — | 减速度上限，米每二次方秒 † |
| 10 | `use_collision_detection` | `bool` | optional | 接近段是否做碰撞检查 † |
| 11 | `costmap_topic` | `string` | — | 代价地图通道 † |
| 12 | `footprint_topic` | `string` | — | 足迹通道 † |
| 13 | `projection_time` | `double` | — | 前向投影时间，秒 † |
| 14 | `simulation_time_step` | `double` | — | 碰撞投影的仿真步长，秒 † |
| 15 | `dock_collision_threshold` | `double` | — | 碰撞判定的距离阈值，米 † |
| 16 | `transform_tolerance` | `double` | — | 变换查询容忍，秒 † |
| 17 | `robot_radius` | `double` | — | 机器人半径，米 † |
| 18 | `trajectory_topic` | `string` | — | 对接轨迹通道 † |

(msg-autonomy-task-proto-dockingoptions)=
### DockingOptions

完整名 `autonomy.task.proto.DockingOptions`；定义于 `task/charging.proto:166`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `controller_frequency` | `double` | — | 对接控制频率，赫兹；缺省 50 † |
| 2 | `initial_perception_timeout` | `double` | — | 初次识别超时，秒；缺省 5 † |
| 3 | `wait_charge_timeout` | `double` | — | 等待充电建立超时，秒；缺省 5 † |
| 4 | `dock_approach_timeout` | `double` | — | 接近段超时，秒；缺省 30 † |
| 5 | `undock_linear_tolerance` | `double` | — | 退桩位置容差，米；缺省 0.05 † |
| 6 | `undock_angular_tolerance` | `double` | — | 退桩朝向容差，弧度；缺省 0.05 † |
| 7 | `max_retries` | `int32` | — | 失败重试次数；缺省 3 † |
| 8 | `base_frame` | `string` | — | 机体坐标系 † |
| 9 | `fixed_frame` | `string` | — | 固定坐标系 † |
| 10 | `dock_backwards` | `bool` | — | 是否倒车对接 † |
| 11 | `dock_prestaging_tolerance` | `double` | — | 预备位到点容差，米；缺省 0.5 † |
| 12 | `cmd_vel_topic` | `string` | — | 速度指令通道 † |
| 13 | `dock_database` | `string` | — | 桩位数据库文件 † |
| 14 | `controller` | [`DockControllerOptions`](task.md#msg-autonomy-task-proto-dockcontrolleroptions) | — | 对接控制参数 † |
| 15 | `plugins` | [`DockPluginSpec`](task.md#msg-autonomy-task-proto-dockpluginspec) | repeated | 对接插件列表 † |
| 16 | `docks` | [`DockInstance`](task.md#msg-autonomy-task-proto-dockinstance) | repeated | 桩位列表 † |
| 17 | `auto_recharge` | [`AutoRechargeOptions`](task.md#msg-autonomy-task-proto-autorechargeoptions) | — | 自动回充参数 † |

(msg-autonomy-task-proto-autorechargeoptions)=
### AutoRechargeOptions

完整名 `autonomy.task.proto.AutoRechargeOptions`；定义于 `task/charging.proto:187`。

Low-SOC return-to-dock supervisor (hysteresis + cooldown). Percent is 0-100.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `enable` | `bool` | — | 是否启用自动回充 † |
| 2 | `return_percent` | `float` | — | 低于该电量去充电，百分数；缺省 20 † |
| 3 | `resume_percent` | `float` | — | 高于该电量退桩，百分数；缺省 95 † |
| 4 | `auto_undock` | `bool` | — | 充满后是否自动退桩 † |
| 5 | `battery_stale_sec` | `float` | — | 电池数据过期阈值，秒；缺省 5 † |
| 6 | `cooldown_sec` | `float` | — | 失败或取消后的冷却时间，秒；缺省 60 † |
| 7 | `max_consecutive_failures` | `int32` | — | 连续失败上限；达到后停止自动回充 † |
| 8 | `preferred_dock_id` | `string` | — | 优先使用的桩 † |
| 9 | `skip_if_teleop` | `bool` | — | 遥控接管时跳过自动回充 † |
| 10 | `max_hold_charge_sec` | `float` | — | 满电后继续充电的最长时间，秒 † |
| 11 | `battery_state_topic` | `string` | — | 电池状态通道 † |

(msg-autonomy-task-proto-dockcommand)=
### 枚举 DockCommand

完整名 `autonomy.task.proto.DockCommand`；定义于 `task/charging.proto:29`。

charging — OpenNav docking procedure (no ROS). Dock / undock goals ride ChargingGoal; the tick-based DockingEngine owns the vision-control loop.

| 值 | 数值 |
|---|---|
| `DOCK_CMD_UNSPECIFIED` | 0 |
| `DOCK_CMD_START` | 1 |
| `DOCK_CMD_STOP` | 2 |
| `DOCK_CMD_PAUSE` | 3 |
| `DOCK_CMD_RESUME` | 4 |
| `DOCK_CMD_CANCEL` | 5 |
| `DOCK_CMD_UNDOCK` | 6 |

(msg-autonomy-task-proto-dockstatus)=
### 枚举 DockStatus

完整名 `autonomy.task.proto.DockStatus`；定义于 `task/charging.proto:39`。

| 值 | 数值 |
|---|---|
| `DOCK_STATUS_UNKNOWN` | 0 |
| `DOCK_STATUS_IDLE` | 1 |
| `DOCK_STATUS_SEARCHING` | 2 |
| `DOCK_STATUS_APPROACHING` | 3 |
| `DOCK_STATUS_DOCKING` | 4 |
| `DOCK_STATUS_CHARGING` | 5 |
| `DOCK_STATUS_UNDOCKING` | 6 |
| `DOCK_STATUS_SUCCEEDED` | 7 |
| `DOCK_STATUS_FAILED` | 8 |
| `DOCK_STATUS_CANCELED` | 9 |

(msg-autonomy-task-proto-dockphase)=
### 枚举 DockPhase

完整名 `autonomy.task.proto.DockPhase`；定义于 `task/charging.proto:52`。

| 值 | 数值 |
|---|---|
| `DOCK_PHASE_NONE` | 0 |
| `DOCK_PHASE_NAV_TO_STAGING` | 1 |
| `DOCK_PHASE_INITIAL_PERCEPTION` | 2 |
| `DOCK_PHASE_CONTROLLING` | 3 |
| `DOCK_PHASE_WAIT_FOR_CHARGE` | 4 |
| `DOCK_PHASE_RETRY` | 5 |
| `DOCK_PHASE_UNDOCKING` | 6 |
| `DOCK_PHASE_HOLD_CHARGE` | 7 |

## `task/common.proto`

包：`autonomy.task.proto`。0 个消息、2 个枚举。

(msg-autonomy-task-proto-cmd)=
### 枚举 Cmd

完整名 `autonomy.task.proto.Cmd`；定义于 `task/common.proto:19`。

| 值 | 数值 |
|---|---|
| `UNSPECIFIED` | 0 |
| `START` | 1 |
| `CANCEL` | 2 |
| `PAUSE` | 3 |
| `RESUME` | 4 |

(msg-autonomy-task-proto-status)=
### 枚举 Status

完整名 `autonomy.task.proto.Status`；定义于 `task/common.proto:27`。

| 值 | 数值 |
|---|---|
| `UNKNOWN` | 0 |
| `RUNNING` | 1 |
| `PAUSED` | 2 |
| `SUCCEEDED` | 3 |
| `FAILED` | 4 |
| `CANCELED` | 5 |

## `task/exploration.proto`

包：`autonomy.task.proto`。3 个消息、2 个枚举。

(msg-autonomy-task-proto-explorationgoal)=
### ExplorationGoal

完整名 `autonomy.task.proto.ExplorationGoal`；定义于 `task/exploration.proto:46`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`ExplorationCommand`](task.md#msg-autonomy-task-proto-explorationcommand) | — | 探索命令枚举 † |
| 3 | `area` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | — | 探索区域多边形 † |
| 4 | `map_name` | `string` | — | 结果地图名 † |
| 5 | `coverage_target` | `float` | — | 目标覆盖率，0 到 1 † |
| 6 | `enable_mapping` | `bool` | — | 是否同时建图 † |
| 7 | `no_go_areas` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | repeated | 禁行区列表 † |

(msg-autonomy-task-proto-explorationfeedback)=
### ExplorationFeedback

完整名 `autonomy.task.proto.ExplorationFeedback`；定义于 `task/exploration.proto:56`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`ExplorationStatus`](task.md#msg-autonomy-task-proto-explorationstatus) | — | 探索状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `explored_area` | `float` | — | 已探索面积，平方米 † |
| 4 | `exploration_progress` | `float` | — | 探索进度，0 到 1 † |
| 5 | `map_name` | `string` | — | 地图名 † |

(msg-autonomy-task-proto-explorationresult)=
### ExplorationResult

完整名 `autonomy.task.proto.ExplorationResult`；定义于 `task/exploration.proto:64`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`ExplorationStatus`](task.md#msg-autonomy-task-proto-explorationstatus) | — | 终态状态 † |
| 3 | `map_name` | `string` | — | 地图名 † |

(msg-autonomy-task-proto-explorationcommand)=
### 枚举 ExplorationCommand

完整名 `autonomy.task.proto.ExplorationCommand`；定义于 `task/exploration.proto:24`。

exploration — aligned with bridge ExplorationCommand.

| 值 | 数值 |
|---|---|
| `EXPLORATION_CMD_UNSPECIFIED` | 0 |
| `EXPLORATION_CMD_START` | 1 |
| `EXPLORATION_CMD_STOP` | 2 |
| `EXPLORATION_CMD_PAUSE` | 3 |
| `EXPLORATION_CMD_RESUME` | 4 |
| `EXPLORATION_CMD_CANCEL` | 5 |
| `EXPLORATION_CMD_SET_AREA` | 6 |
| `EXPLORATION_CMD_SAVE_MAP` | 7 |

(msg-autonomy-task-proto-explorationstatus)=
### 枚举 ExplorationStatus

完整名 `autonomy.task.proto.ExplorationStatus`；定义于 `task/exploration.proto:35`。

| 值 | 数值 |
|---|---|
| `EXPLORATION_STATUS_UNKNOWN` | 0 |
| `EXPLORATION_STATUS_IDLE` | 1 |
| `EXPLORATION_STATUS_PLANNING` | 2 |
| `EXPLORATION_STATUS_EXPLORING` | 3 |
| `EXPLORATION_STATUS_PAUSED` | 4 |
| `EXPLORATION_STATUS_SUCCEEDED` | 5 |
| `EXPLORATION_STATUS_FAILED` | 6 |
| `EXPLORATION_STATUS_CANCELED` | 7 |

## `task/localization.proto`

包：`autonomy.task.proto`。3 个消息、3 个枚举。

(msg-autonomy-task-proto-localizationgoal)=
### LocalizationGoal

完整名 `autonomy.task.proto.LocalizationGoal`；定义于 `task/localization.proto:52`。

定位任务目标：选算法、给配置文件与状态文件，可选给初始位姿。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`LocalizationCommand`](task.md#msg-autonomy-task-proto-localizationcommand) | — | 定位命令枚举 † |
| 3 | `algorithm` | [`LocalizationAlgorithm`](task.md#msg-autonomy-task-proto-localizationalgorithm) | — | 定位算法枚举 † |
| 4 | `configuration_directory` | `string` | — | Lua 配置目录 † |
| 5 | `configuration_basename` | `string` | — | Lua 配置文件名 † |
| 6 | `load_state_filename` | `string` | — | 要载入的状态文件，如 .pbstream † |
| 7 | `load_frozen_state` | `bool` | — | 载入后冻结状态 † |
| 8 | `save_state_filename` | `string` | — | 结束时保存的状态文件 † |
| 9 | `atlas_vocab_path` | `string` | — | Atlas 词袋路径 † |
| 10 | `atlas_map_path` | `string` | — | Atlas 地图路径 † |
| 11 | `initial_pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovarianceStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariancestamped) | — | 初始位姿及其协方差 † |

(msg-autonomy-task-proto-localizationfeedback)=
### LocalizationFeedback

完整名 `autonomy.task.proto.LocalizationFeedback`；定义于 `task/localization.proto:66`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`LocalizationStatus`](task.md#msg-autonomy-task-proto-localizationstatus) | — | 定位状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `active_algorithm` | [`LocalizationAlgorithm`](task.md#msg-autonomy-task-proto-localizationalgorithm) | — | 当前算法 † |
| 4 | `localization_quality` | `float` | — | 定位质量，0 到 1 † |

(msg-autonomy-task-proto-localizationresult)=
### LocalizationResult

完整名 `autonomy.task.proto.LocalizationResult`；定义于 `task/localization.proto:73`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`LocalizationStatus`](task.md#msg-autonomy-task-proto-localizationstatus) | — | 终态状态 † |
| 3 | `saved_state_filename` | `string` | — | 保存的状态文件 † |

(msg-autonomy-task-proto-localizationalgorithm)=
### 枚举 LocalizationAlgorithm

完整名 `autonomy.task.proto.LocalizationAlgorithm`；定义于 `task/localization.proto:24`。

localization — SLAM / localization backend control.

| 值 | 数值 |
|---|---|
| `LOCALIZATION_ALGO_UNSPECIFIED` | 0 |
| `LOCALIZATION_ALGO_AMCL` | 1 |
| `LOCALIZATION_ALGO_CARTOGRAPHER` | 2 |
| `LOCALIZATION_ALGO_ATLAS` | 3 |

(msg-autonomy-task-proto-localizationcommand)=
### 枚举 LocalizationCommand

完整名 `autonomy.task.proto.LocalizationCommand`；定义于 `task/localization.proto:31`。

| 值 | 数值 |
|---|---|
| `LOCALIZATION_CMD_UNSPECIFIED` | 0 |
| `LOCALIZATION_CMD_START` | 1 |
| `LOCALIZATION_CMD_STOP` | 2 |
| `LOCALIZATION_CMD_PAUSE` | 3 |
| `LOCALIZATION_CMD_RESUME` | 4 |
| `LOCALIZATION_CMD_SWITCH_ALGORITHM` | 5 |
| `LOCALIZATION_CMD_SET_INITIAL_POSE` | 6 |

(msg-autonomy-task-proto-localizationstatus)=
### 枚举 LocalizationStatus

完整名 `autonomy.task.proto.LocalizationStatus`；定义于 `task/localization.proto:41`。

| 值 | 数值 |
|---|---|
| `LOCALIZATION_STATUS_UNKNOWN` | 0 |
| `LOCALIZATION_STATUS_IDLE` | 1 |
| `LOCALIZATION_STATUS_INITIALIZING` | 2 |
| `LOCALIZATION_STATUS_RUNNING` | 3 |
| `LOCALIZATION_STATUS_PAUSED` | 4 |
| `LOCALIZATION_STATUS_SUCCEEDED` | 5 |
| `LOCALIZATION_STATUS_FAILED` | 6 |
| `LOCALIZATION_STATUS_CANCELED` | 7 |

## `task/manipulation.proto`

包：`autonomy.task.proto`。4 个消息、0 个枚举。

(msg-autonomy-task-proto-manipulationaction)=
### ManipulationAction

完整名 `autonomy.task.proto.ManipulationAction`；定义于 `task/manipulation.proto:29`。

manipulation — arm plan / execute (MoveIt move_group goals).

该消息没有字段。

(msg-autonomy-task-proto-manipulationaction-goal)=
### Goal

完整名 `autonomy.task.proto.ManipulationAction.Goal`；定义于 `task/manipulation.proto:30`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 动作标识 † |
| 2 | `cmd` | [`Cmd`](task.md#msg-autonomy-task-proto-cmd) | — | 机械臂命令枚举 † |
| 3 | `group` | `string` | — | 规划组名 † |
| 4 | `planner` | `string` | — | 规划器名 † |
| 5 | `joint_positions` | `double` | repeated | 目标关节角，弧度 † |
| 6 | `joint_names` | `string` | repeated | 与关节角对应的关节名 † |
| 7 | `pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标末端位姿 † |
| 8 | `execute` | `bool` | — | 是否执行求解出的轨迹 † |
| 9 | `capability` | `string` | — | 能力名 † |
| 10 | `motion_plan` | [`automsgs.msgs.moveit_msgs.MotionPlanRequest`](manipulation.md#msg-automsgs-msgs-moveit-msgs-motionplanrequest) | — | Prefer this when set (overrides joint_positions / pose / planner fields). |
| 11 | `replace_execution` | `bool` | — | If true, preempt an in-flight trajectory before executing. |
| 12 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 13 | `replan_attempts` | `uint32` | — | Additional attempts after scene invalidation. Zero disables replanning. |
| 14 | `named_state` | `string` | — | SRDF <group_state> name; fills joint goal when joint_positions is empty. |
| 15 | `collision_object` | [`automsgs.msgs.moveit_msgs.CollisionObject`](manipulation.md#msg-automsgs-msgs-moveit-msgs-collisionobject) | — | If set, apply to the planning scene and return (no motion plan). |

(msg-autonomy-task-proto-manipulationaction-feedback)=
### Feedback

完整名 `autonomy.task.proto.ManipulationAction.Feedback`；定义于 `task/manipulation.proto:52`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`Status`](task.md#msg-autonomy-task-proto-status) | — | 执行状态 † |
| 2 | `progress` | `float` | — | 进度，0 到 1 † |
| 3 | `executing` | `bool` | — | — |
| 4 | `phase` | `string` | — | — |

(msg-autonomy-task-proto-manipulationaction-result)=
### Result

完整名 `autonomy.task.proto.ManipulationAction.Result`；定义于 `task/manipulation.proto:58`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`Status`](task.md#msg-autonomy-task-proto-status) | — | 终态状态 † |
| 2 | `error` | `string` | — | 错误说明 † |
| 3 | `error_code` | `int32` | — | 错误码 † |
| 4 | `trajectory` | [`automsgs.msgs.moveit_msgs.RobotTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robottrajectory) | — | 求解出的机器人轨迹 † |
| 5 | `cartesian_fraction` | `double` | — | 笛卡尔路径完成比例，0–1；非笛卡尔规划保持 0 † |
| 6 | `detail` | `string` | — | — |
| 7 | `protocol_version` | `uint32` | — | — |
| 8 | `ready` | `bool` | — | — |
| 9 | `executing` | `bool` | — | — |
| 10 | `loopback` | `bool` | — | — |
| 11 | `motion_stopped` | `bool` | — | True after cancel once Execute is idle. Not a certified e-stop. |
| 12 | `joints` | [`automsgs.msgs.sensor_msgs.JointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-jointstate) | — | — |
| 13 | `named_states` | `string` | repeated | — |
| 14 | `object_ids` | `string` | repeated | — |
| 15 | `pipelines` | `string` | repeated | — |
| 16 | `planner_id` | `string` | — | — |
| 17 | `group` | `string` | — | — |
| 18 | `last_plan_duration_seconds` | `double` | — | — |

## `task/mapping.proto`

包：`autonomy.task.proto`。3 个消息、2 个枚举。

(msg-autonomy-task-proto-mappinggoal)=
### MappingGoal

完整名 `autonomy.task.proto.MappingGoal`；定义于 `task/mapping.proto:48`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`MapCommand`](task.md#msg-autonomy-task-proto-mapcommand) | — | 建图命令枚举 † |
| 3 | `map_name` | `string` | oneof:params | 地图名 † |
| 4 | `initial_pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovarianceStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariancestamped) | oneof:params | 建图起点位姿 † |
| 5 | `keep_out_zone` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | oneof:params | 不参与建图的区域 † |
| 6 | `zone_id` | `string` | oneof:params | 区域标识 † |

(msg-autonomy-task-proto-mappingfeedback)=
### MappingFeedback

完整名 `autonomy.task.proto.MappingFeedback`；定义于 `task/mapping.proto:59`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`MapStatus`](task.md#msg-autonomy-task-proto-mapstatus) | — | 建图状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `current_map_name` | `string` | — | 当前地图名 † |

(msg-autonomy-task-proto-mappingresult)=
### MappingResult

完整名 `autonomy.task.proto.MappingResult`；定义于 `task/mapping.proto:65`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`MapStatus`](task.md#msg-autonomy-task-proto-mapstatus) | — | 终态状态 † |
| 3 | `current_map_name` | `string` | — | 当前地图名 † |

(msg-autonomy-task-proto-mapcommand)=
### 枚举 MapCommand

完整名 `autonomy.task.proto.MapCommand`；定义于 `task/mapping.proto:29`。

mapping — aligned with bridge MapCommand.

| 值 | 数值 |
|---|---|
| `MAP_CMD_UNSPECIFIED` | 0 |
| `MAP_CMD_LOAD` | 1 |
| `MAP_CMD_SWITCH` | 2 |
| `MAP_CMD_SET_INITIAL_POSE` | 3 |
| `MAP_CMD_CLEAR_COSTMAP` | 4 |
| `MAP_CMD_ADD_KEEP_OUT_ZONE` | 5 |
| `MAP_CMD_REMOVE_KEEP_OUT_ZONE` | 6 |
| `MAP_CMD_CANCEL` | 7 |

(msg-autonomy-task-proto-mapstatus)=
### 枚举 MapStatus

完整名 `autonomy.task.proto.MapStatus`；定义于 `task/mapping.proto:40`。

| 值 | 数值 |
|---|---|
| `MAP_STATUS_UNKNOWN` | 0 |
| `MAP_STATUS_IDLE` | 1 |
| `MAP_STATUS_LOADING` | 2 |
| `MAP_STATUS_SUCCEEDED` | 3 |
| `MAP_STATUS_FAILED` | 4 |

## `task/navigation.proto`

包：`autonomy.task.proto`。3 个消息、3 个枚举。

(msg-autonomy-task-proto-navigationgoal)=
### NavigationGoal

完整名 `autonomy.task.proto.NavigationGoal`；定义于 `task/navigation.proto:54`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`NavigationCommand`](task.md#msg-autonomy-task-proto-navigationcommand) | — | 导航命令枚举 † |
| 3 | `mode` | [`NavigationMode`](task.md#msg-autonomy-task-proto-navigationmode) | — | 导航模式枚举 † |
| 4 | `goals` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | 目标位姿列表；单点多目标由 mode 决定 † |
| 5 | `plugins` | [`NavigationPluginOptions`](task.md#msg-autonomy-task-proto-navigationpluginoptions) | — | 本次任务的插件覆盖 † |
| 6 | `timeout_sec` | `float` | — | 整段导航超时，秒；0 表示不设 † |

(msg-autonomy-task-proto-navigationfeedback)=
### NavigationFeedback

完整名 `autonomy.task.proto.NavigationFeedback`；定义于 `task/navigation.proto:63`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`NavigationStatus`](task.md#msg-autonomy-task-proto-navigationstatus) | — | 导航状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `current_waypoint_index` | `int32` | — | 当前航点序号 † |
| 4 | `total_waypoints` | `int32` | — | 航点总数 † |
| 5 | `distance_remaining` | `float` | — | 剩余距离，米 † |
| 6 | `current_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 当前位姿 † |

(msg-autonomy-task-proto-navigationresult)=
### NavigationResult

完整名 `autonomy.task.proto.NavigationResult`；定义于 `task/navigation.proto:72`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`NavigationStatus`](task.md#msg-autonomy-task-proto-navigationstatus) | — | 终态状态 † |

(msg-autonomy-task-proto-navigationmode)=
### 枚举 NavigationMode

完整名 `autonomy.task.proto.NavigationMode`；定义于 `task/navigation.proto:27`。

navigation — aligned with bridge NavigationCommand / nav_msgs actions.

| 值 | 数值 |
|---|---|
| `NAV_MODE_UNSPECIFIED` | 0 |
| `NAV_MODE_SINGLE_POSE` | 1 |
| `NAV_MODE_THROUGH_POSES` | 2 |

(msg-autonomy-task-proto-navigationcommand)=
### 枚举 NavigationCommand

完整名 `autonomy.task.proto.NavigationCommand`；定义于 `task/navigation.proto:33`。

| 值 | 数值 |
|---|---|
| `NAV_CMD_UNSPECIFIED` | 0 |
| `NAV_CMD_START` | 1 |
| `NAV_CMD_STOP` | 2 |
| `NAV_CMD_CANCEL` | 3 |
| `NAV_CMD_RESUME` | 4 |
| `NAV_CMD_PAUSE` | 5 |
| `NAV_CMD_REPLAN` | 6 |

(msg-autonomy-task-proto-navigationstatus)=
### 枚举 NavigationStatus

完整名 `autonomy.task.proto.NavigationStatus`；定义于 `task/navigation.proto:43`。

| 值 | 数值 |
|---|---|
| `NAV_STATUS_UNKNOWN` | 0 |
| `NAV_STATUS_IDLE` | 1 |
| `NAV_STATUS_PLANNING` | 2 |
| `NAV_STATUS_NAVIGATING` | 3 |
| `NAV_STATUS_PAUSED` | 4 |
| `NAV_STATUS_SUCCEEDED` | 5 |
| `NAV_STATUS_FAILED` | 6 |
| `NAV_STATUS_CANCELED` | 7 |

## `task/task_common.proto`

包：`autonomy.task.proto`。4 个消息、0 个枚举。

(msg-autonomy-task-proto-taskheader)=
### TaskHeader

完整名 `autonomy.task.proto.TaskHeader`；定义于 `task/task_common.proto:26`。

Internal task envelope (lighter than bridge RequestHeader).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `stamp` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 任务下发时间 † |
| 2 | `task_id` | `string` | — | 任务标识 † |
| 3 | `client_id` | `string` | — | 发起方标识 † |
| 4 | `task_type` | [`automsgs.msgs.vehicle_msgs.RobotTaskType`](control.md#msg-automsgs-msgs-vehicle-msgs-robottasktype) | — | 任务类型枚举 † |

(msg-autonomy-task-proto-taskresult)=
### TaskResult

完整名 `autonomy.task.proto.TaskResult`；定义于 `task/task_common.proto:33`。

所有任务结果的公共部分。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.msgs.vehicle_msgs.RobotTaskStatus`](control.md#msg-automsgs-msgs-vehicle-msgs-robottaskstatus) | — | 终态状态枚举 † |
| 2 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 3 | `message` | `string` | — | 结果说明 † |

(msg-autonomy-task-proto-taskprogress)=
### TaskProgress

完整名 `autonomy.task.proto.TaskProgress`；定义于 `task/task_common.proto:39`。

任务进度：百分比之外的一句说明。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `progress` | `float` | — | [0, 1] |
| 2 | `detail` | `string` | — | 进度说明 † |

(msg-autonomy-task-proto-navigationpluginoptions)=
### NavigationPluginOptions

完整名 `autonomy.task.proto.NavigationPluginOptions`；定义于 `task/task_common.proto:45`。

Plugin selection shared by navigation / tracking tasks.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `planner_id` | `string` | — | 全局规划器插件 id † |
| 2 | `controller_id` | `string` | — | 控制器插件 id † |
| 3 | `goal_checker_id` | `string` | — | 到点检查器 id † |
| 4 | `behavior_tree` | `string` | — | 本次任务使用的行为树文件 † |

## `task/task_options.proto`

包：`autonomy.task.proto`。6 个消息、0 个枚举。

(msg-autonomy-task-proto-taskappoptions)=
### TaskAppOptions

完整名 `autonomy.task.proto.TaskAppOptions`；定义于 `task/task_options.proto:24`。

Lua: config/task_options.lua (future) / task_server configuration.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `enable_navigation` | `bool` | — | 是否启用导航应用 † |
| 2 | `enable_tracking` | `bool` | — | 是否启用跟随应用 † |
| 3 | `enable_teleop` | `bool` | — | 是否启用遥操应用 † |
| 5 | `enable_charging` | `bool` | — | 是否启用回充应用 † |
| 6 | `enable_mapping` | `bool` | — | 是否启用建图应用 † |
| 7 | `enable_localization` | `bool` | — | 是否启用定位应用 † |
| 8 | `enable_exploration_bridge` | `bool` | — | 是否启用探索桥接 † |
| 9 | `enable_manipulation` | `bool` | — | 是否启用机械臂应用 † |
| 10 | `enable_voice` | `bool` | — | 是否启用语音应用 † |

保留字段：`4`, `"enable_exploration"`。

(msg-autonomy-task-proto-scheduleroptions)=
### SchedulerOptions

完整名 `autonomy.task.proto.SchedulerOptions`；定义于 `task/task_options.proto:38`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `exclusive_navigation_tasks` | `bool` | — | Only one navigation-class task at a time (NavigatorMuxer semantics). |
| 2 | `feedback_period_ms` | `uint32` | — | 反馈周期，毫秒 † |
| 3 | `default_task_timeout_sec` | `float` | — | 默认任务超时，秒；0 表示不设超时 † |
| 4 | `allow_preemption` | `bool` | optional | When exclusive slot is held, cancel the holder and grant the new task (Nav2-style preemption). When false, RequestActivation rejects. Unset => TaskScheduler defaults to true. |

(msg-autonomy-task-proto-activetasksnapshot)=
### ActiveTaskSnapshot

完整名 `autonomy.task.proto.ActiveTaskSnapshot`；定义于 `task/task_options.proto:49`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `task_type` | [`automsgs.msgs.vehicle_msgs.RobotTaskType`](control.md#msg-automsgs-msgs-vehicle-msgs-robottasktype) | — | 任务类型 † |
| 2 | `task_status` | [`automsgs.msgs.vehicle_msgs.RobotTaskStatus`](control.md#msg-automsgs-msgs-vehicle-msgs-robottaskstatus) | — | 任务状态 † |
| 3 | `task_id` | `string` | — | 任务标识 † |
| 4 | `client_id` | `string` | — | 发起方标识 † |
| 5 | `progress` | `float` | — | 进度，0 到 1 † |

(msg-autonomy-task-proto-taskserveroptions)=
### TaskServerOptions

完整名 `autonomy.task.proto.TaskServerOptions`；定义于 `task/task_options.proto:57`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `scheduler` | [`SchedulerOptions`](task.md#msg-autonomy-task-proto-scheduleroptions) | — | 调度器参数 † |
| 2 | `apps` | [`TaskAppOptions`](task.md#msg-autonomy-task-proto-taskappoptions) | — | 应用开关 † |
| 3 | `config_directory` | `string` | — | 任务配置目录 † |
| 4 | `behavior_trees` | [`TaskBehaviorTreeOptions`](task.md#msg-autonomy-task-proto-taskbehaviortreeoptions) | — | 各任务的行为树配置 † |

(msg-autonomy-task-proto-taskbehaviortreeprofile)=
### TaskBehaviorTreeProfile

完整名 `autonomy.task.proto.TaskBehaviorTreeProfile`；定义于 `task/task_options.proto:65`。

Per-task behavior tree profile (granularity: plugins + default XML + tick rate).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `default_tree_file` | `string` | — | Relative to TaskServerOptions.config_directory, e.g. "task/behavior_tree/navigation/navigate_to_pose.xml" |
| 2 | `alternate_tree_file` | `string` | — | Optional second tree (navigation: through poses, tracking: target pose, …). |
| 3 | `plugin_lib_names` | `string` | repeated | 行为树节点插件库名列表 † |
| 4 | `plugin_lib_path` | `string` | — | 插件库搜索路径 † |
| 5 | `bt_loop_duration_ms` | `uint32` | — | 行为树 tick 周期，毫秒 † |
| 6 | `default_server_timeout_ms` | `uint32` | — | 动作服务默认超时，毫秒 † |

(msg-autonomy-task-proto-taskbehaviortreeoptions)=
### TaskBehaviorTreeOptions

完整名 `autonomy.task.proto.TaskBehaviorTreeOptions`；定义于 `task/task_options.proto:77`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `navigation` | [`TaskBehaviorTreeProfile`](task.md#msg-autonomy-task-proto-taskbehaviortreeprofile) | — | 导航任务的行为树配置 † |
| 2 | `tracking` | [`TaskBehaviorTreeProfile`](task.md#msg-autonomy-task-proto-taskbehaviortreeprofile) | — | 跟随任务的配置 † |
| 3 | `teleop` | [`TaskBehaviorTreeProfile`](task.md#msg-autonomy-task-proto-taskbehaviortreeprofile) | — | 遥操任务的配置 † |
| 5 | `charging` | [`TaskBehaviorTreeProfile`](task.md#msg-autonomy-task-proto-taskbehaviortreeprofile) | — | 回充任务的配置 † |
| 6 | `mapping` | [`TaskBehaviorTreeProfile`](task.md#msg-autonomy-task-proto-taskbehaviortreeprofile) | — | 建图任务的配置 † |
| 7 | `localization` | [`TaskBehaviorTreeProfile`](task.md#msg-autonomy-task-proto-taskbehaviortreeprofile) | — | 定位任务的配置 † |

保留字段：`4`, `"exploration"`。

## `task/teleop.proto`

包：`autonomy.task.proto`。3 个消息、2 个枚举。

(msg-autonomy-task-proto-teleopgoal)=
### TeleopGoal

完整名 `autonomy.task.proto.TeleopGoal`；定义于 `task/teleop.proto:44`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`TeleopCommand`](task.md#msg-autonomy-task-proto-teleopcommand) | — | 遥操命令枚举 † |
| 3 | `velocity` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 目标速度 † |
| 4 | `session_timeout` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 会话超时，超时自动停车 † |
| 5 | `max_linear_speed` | `float` | — | 线速度上限，米每秒 † |
| 6 | `max_angular_speed` | `float` | — | 角速度上限，弧度每秒 † |
| 7 | `watchdog_timeout_sec` | `float` | — | 指令看门狗超时，秒 † |
| 8 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查；只用于调试 † |

(msg-autonomy-task-proto-teleopfeedback)=
### TeleopFeedback

完整名 `autonomy.task.proto.TeleopFeedback`；定义于 `task/teleop.proto:55`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`TeleopStatus`](task.md#msg-autonomy-task-proto-teleopstatus) | — | 遥操状态枚举 † |
| 2 | `applied_velocity` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 实际生效的速度 † |
| 3 | `task_id` | `string` | — | Populated from the accepted goal while goal admission is settled. |
| 4 | `client_id` | `string` | — | 当前占用会话的客户端 † |

(msg-autonomy-task-proto-teleopresult)=
### TeleopResult

完整名 `autonomy.task.proto.TeleopResult`；定义于 `task/teleop.proto:63`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`TeleopStatus`](task.md#msg-autonomy-task-proto-teleopstatus) | — | 终态状态 † |

(msg-autonomy-task-proto-teleopcommand)=
### 枚举 TeleopCommand

完整名 `autonomy.task.proto.TeleopCommand`；定义于 `task/teleop.proto:29`。

teleop — aligned with bridge TeleopCommand (Bidi stream).

| 值 | 数值 |
|---|---|
| `TELEOP_CMD_UNSPECIFIED` | 0 |
| `TELEOP_CMD_START` | 1 |
| `TELEOP_CMD_STOP` | 2 |
| `TELEOP_CMD_VELOCITY` | 3 |

(msg-autonomy-task-proto-teleopstatus)=
### 枚举 TeleopStatus

完整名 `autonomy.task.proto.TeleopStatus`；定义于 `task/teleop.proto:36`。

| 值 | 数值 |
|---|---|
| `TELEOP_STATUS_UNKNOWN` | 0 |
| `TELEOP_STATUS_IDLE` | 1 |
| `TELEOP_STATUS_ACTIVE` | 2 |
| `TELEOP_STATUS_TIMEOUT` | 3 |
| `TELEOP_STATUS_REJECTED` | 4 |

## `task/track.proto`

包：`autonomy.task.proto`。4 个消息、0 个枚举。

(msg-autonomy-task-proto-trackaction)=
### TrackAction

完整名 `autonomy.task.proto.TrackAction`；定义于 `task/track.proto:22`。

该消息没有字段。

(msg-autonomy-task-proto-trackaction-goal)=
### Goal

完整名 `autonomy.task.proto.TrackAction.Goal`；定义于 `task/track.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 动作标识 † |
| 2 | `cmd` | [`Cmd`](task.md#msg-autonomy-task-proto-cmd) | — | 命令枚举 † |
| 3 | `distance` | `float` | — | m follow distance |
| 4 | `pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | oneof:target | 目标位姿 † |
| 5 | `track_id` | `string` | oneof:target | 跟踪目标标识 † |

(msg-autonomy-task-proto-trackaction-feedback)=
### Feedback

完整名 `autonomy.task.proto.TrackAction.Feedback`；定义于 `task/track.proto:32`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`Status`](task.md#msg-autonomy-task-proto-status) | — | 状态 † |
| 2 | `distance` | `float` | — | 与目标的距离，米 † |
| 3 | `pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标当前位姿 † |

(msg-autonomy-task-proto-trackaction-result)=
### Result

完整名 `autonomy.task.proto.TrackAction.Result`；定义于 `task/track.proto:37`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`Status`](task.md#msg-autonomy-task-proto-status) | — | 终态状态 † |
| 2 | `error` | `string` | — | 错误说明 † |

## `task/tracker.proto`

包：`autonomy.task.proto`。3 个消息、3 个枚举。

(msg-autonomy-task-proto-trackergoal)=
### TrackerGoal

完整名 `autonomy.task.proto.TrackerGoal`；定义于 `task/tracker.proto:55`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`TrackerCommand`](task.md#msg-autonomy-task-proto-trackercommand) | — | 跟随命令枚举 † |
| 3 | `mode` | [`TrackerMode`](task.md#msg-autonomy-task-proto-trackermode) | — | 跟随模式枚举 † |
| 4 | `follow_distance` | `float` | — | 保持的跟随距离，米 † |
| 5 | `follow_angle` | `float` | — | 保持的方位角，弧度 † |
| 6 | `session_timeout_sec` | `float` | — | 会话超时，秒 † |
| 7 | `reacquire_on_lost` | `bool` | — | 丢失后是否重新捕获 † |
| 8 | `target_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | oneof:target | 目标位姿 † |
| 9 | `target_id` | `string` | oneof:target | 目标标识 † |

(msg-autonomy-task-proto-trackerfeedback)=
### TrackerFeedback

完整名 `autonomy.task.proto.TrackerFeedback`；定义于 `task/tracker.proto:69`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`TrackerStatus`](task.md#msg-autonomy-task-proto-trackerstatus) | — | 跟随状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `distance_to_target` | `float` | — | 与目标的当前距离，米 † |
| 4 | `target_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标当前位姿 † |

(msg-autonomy-task-proto-trackerresult)=
### TrackerResult

完整名 `autonomy.task.proto.TrackerResult`；定义于 `task/tracker.proto:76`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`TrackerStatus`](task.md#msg-autonomy-task-proto-trackerstatus) | — | 终态状态 † |

(msg-autonomy-task-proto-trackermode)=
### 枚举 TrackerMode

完整名 `autonomy.task.proto.TrackerMode`；定义于 `task/tracker.proto:27`。

tracking — enum values match bridge Follow* for adapter mapping.

| 值 | 数值 |
|---|---|
| `TRACKER_MODE_UNSPECIFIED` | 0 |
| `TRACKER_MODE_PERSON` | 1 |
| `TRACKER_MODE_TARGET_POSE` | 2 |
| `TRACKER_MODE_TARGET_ID` | 3 |

(msg-autonomy-task-proto-trackercommand)=
### 枚举 TrackerCommand

完整名 `autonomy.task.proto.TrackerCommand`；定义于 `task/tracker.proto:34`。

| 值 | 数值 |
|---|---|
| `TRACKER_CMD_UNSPECIFIED` | 0 |
| `TRACKER_CMD_START` | 1 |
| `TRACKER_CMD_STOP` | 2 |
| `TRACKER_CMD_PAUSE` | 3 |
| `TRACKER_CMD_RESUME` | 4 |
| `TRACKER_CMD_CANCEL` | 5 |
| `TRACKER_CMD_UPDATE_TARGET` | 6 |

(msg-autonomy-task-proto-trackerstatus)=
### 枚举 TrackerStatus

完整名 `autonomy.task.proto.TrackerStatus`；定义于 `task/tracker.proto:44`。

| 值 | 数值 |
|---|---|
| `TRACKER_STATUS_UNKNOWN` | 0 |
| `TRACKER_STATUS_IDLE` | 1 |
| `TRACKER_STATUS_TRACKING` | 2 |
| `TRACKER_STATUS_PAUSED` | 3 |
| `TRACKER_STATUS_TARGET_LOST` | 4 |
| `TRACKER_STATUS_SUCCEEDED` | 5 |
| `TRACKER_STATUS_FAILED` | 6 |
| `TRACKER_STATUS_CANCELED` | 7 |

## `task/voice.proto`

包：`autonomy.task.proto`。3 个消息、3 个枚举。

(msg-autonomy-task-proto-voicegoal)=
### VoiceGoal

完整名 `autonomy.task.proto.VoiceGoal`；定义于 `task/voice.proto:55`。

语音任务目标：按 intent 只填对应的一个子目标。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`TaskHeader`](task.md#msg-autonomy-task-proto-taskheader) | — | 任务头 † |
| 2 | `command` | [`VoiceCommand`](task.md#msg-autonomy-task-proto-voicecommand) | — | 语音命令枚举 † |
| 3 | `intent` | [`VoiceIntent`](task.md#msg-autonomy-task-proto-voiceintent) | — | 语音意图枚举 † |
| 4 | `transcript` | `string` | — | 识别出的文本 † |
| 5 | `navigate` | [`NavigationGoal`](task.md#msg-autonomy-task-proto-navigationgoal) | oneof:payload | 导航子目标 † |
| 6 | `follow` | [`TrackerGoal`](task.md#msg-autonomy-task-proto-trackergoal) | oneof:payload | 跟随子目标 † |
| 7 | `charge` | [`ChargingGoal`](task.md#msg-autonomy-task-proto-charginggoal) | oneof:payload | 回充子目标 † |
| 8 | `explore` | [`ExplorationGoal`](task.md#msg-autonomy-task-proto-explorationgoal) | oneof:payload | 探索子目标 † |

(msg-autonomy-task-proto-voicefeedback)=
### VoiceFeedback

完整名 `autonomy.task.proto.VoiceFeedback`；定义于 `task/voice.proto:68`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`VoiceStatus`](task.md#msg-autonomy-task-proto-voicestatus) | — | 语音状态枚举 † |
| 2 | `progress` | [`TaskProgress`](task.md#msg-autonomy-task-proto-taskprogress) | — | 任务进度 † |
| 3 | `intent` | [`VoiceIntent`](task.md#msg-autonomy-task-proto-voiceintent) | — | 识别出的意图 † |
| 4 | `detail` | `string` | — | 识别或执行说明 † |

(msg-autonomy-task-proto-voiceresult)=
### VoiceResult

完整名 `autonomy.task.proto.VoiceResult`；定义于 `task/voice.proto:75`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | [`TaskResult`](task.md#msg-autonomy-task-proto-taskresult) | — | 结果 † |
| 2 | `final_status` | [`VoiceStatus`](task.md#msg-autonomy-task-proto-voicestatus) | — | 终态状态 † |
| 3 | `intent` | [`VoiceIntent`](task.md#msg-autonomy-task-proto-voiceintent) | — | 识别出的意图 † |

(msg-autonomy-task-proto-voicecommand)=
### 枚举 VoiceCommand

完整名 `autonomy.task.proto.VoiceCommand`；定义于 `task/voice.proto:27`。

voice — Bridge VoiceService → single GoalChannel → domain tasks.

| 值 | 数值 |
|---|---|
| `VOICE_CMD_UNSPECIFIED` | 0 |
| `VOICE_CMD_START` | 1 |
| `VOICE_CMD_CANCEL` | 2 |
| `VOICE_CMD_STOP_ALL` | 3 |

(msg-autonomy-task-proto-voiceintent)=
### 枚举 VoiceIntent

完整名 `autonomy.task.proto.VoiceIntent`；定义于 `task/voice.proto:34`。

| 值 | 数值 |
|---|---|
| `VOICE_INTENT_UNKNOWN` | 0 |
| `VOICE_INTENT_NAVIGATE` | 1 |
| `VOICE_INTENT_FOLLOW` | 2 |
| `VOICE_INTENT_DOCK` | 3 |
| `VOICE_INTENT_UNDOCK` | 4 |
| `VOICE_INTENT_EXPLORE` | 5 |
| `VOICE_INTENT_STOP` | 6 |
| `VOICE_INTENT_CANCEL_ALL` | 7 |

(msg-autonomy-task-proto-voicestatus)=
### 枚举 VoiceStatus

完整名 `autonomy.task.proto.VoiceStatus`；定义于 `task/voice.proto:45`。

| 值 | 数值 |
|---|---|
| `VOICE_STATUS_UNKNOWN` | 0 |
| `VOICE_STATUS_IDLE` | 1 |
| `VOICE_STATUS_DISPATCHING` | 2 |
| `VOICE_STATUS_RUNNING` | 3 |
| `VOICE_STATUS_SUCCEEDED` | 4 |
| `VOICE_STATUS_FAILED` | 5 |
| `VOICE_STATUS_CANCELED` | 6 |

## 小结

本页共 48 个消息、23 个枚举（149 个枚举值）、300 个字段；16 个字段在 proto 里有注释，另有 270 个字段的说明来自 notes 登记，合计 286 个有说明，占 95%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
