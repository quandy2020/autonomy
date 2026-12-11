# RPC：导航、跟随、遥操与任务

覆盖 7 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `rpcs/charge.proto`

包：`automsgs.rpcs.charge`。5 个消息、1 个枚举。

(msg-automsgs-rpcs-charge-returnrequest)=
### ReturnRequest

完整名 `automsgs.rpcs.charge.ReturnRequest`；定义于 `rpcs/charge.proto:59`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `station_id` | `string` | — | Empty = default station. |
| 3 | `goal_id` | `string` | — | 任务标识 † |

(msg-automsgs-rpcs-charge-leaverequest)=
### LeaveRequest

完整名 `automsgs.rpcs.charge.LeaveRequest`；定义于 `rpcs/charge.proto:65`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |

(msg-automsgs-rpcs-charge-goalrequest)=
### GoalRequest

完整名 `automsgs.rpcs.charge.GoalRequest`；定义于 `rpcs/charge.proto:71`。

Shared by Pause / Resume / Cancel. Empty goal_id = current goal.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 要操作的目标标识；空表示当前目标 † |

(msg-automsgs-rpcs-charge-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.charge.GetStatusRequest`；定义于 `rpcs/charge.proto:75`。

该消息没有字段。

(msg-automsgs-rpcs-charge-chargeresponse)=
### ChargeResponse

完整名 `automsgs.rpcs.charge.ChargeResponse`；定义于 `rpcs/charge.proto:78`。

Stream element and GetStatus snapshot.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`ChargeState`](rpcs_navigation.md#msg-automsgs-rpcs-charge-chargestate) | — | 回充状态枚举 † |
| 4 | `progress` | `float` | — | 0..1; unknown may be 0. |
| 5 | `goal_id` | `string` | — | 对应任务标识 † |
| 6 | `station_id` | `string` | — | 充电桩标识 † |
| 7 | `battery_pct` | `float` | — | 0..100 |
| 8 | `active` | `bool` | — | 是否仍在执行 † |
| 9 | `message` | `string` | — | 状态说明 † |

保留字段：`3`。

(msg-automsgs-rpcs-charge-chargestate)=
### 枚举 ChargeState

完整名 `automsgs.rpcs.charge.ChargeState`；定义于 `rpcs/charge.proto:46`。

| 值 | 数值 |
|---|---|
| `CHARGE_STATE_UNKNOWN` | 0 |
| `CHARGE_STATE_IDLE` | 1 |
| `CHARGE_STATE_RETURNING` | 2 |
| `CHARGE_STATE_LEAVING` | 3 |
| `CHARGE_STATE_DOCKED_NOT_CHARGING` | 4 |
| `CHARGE_STATE_CHARGING` | 5 |
| `CHARGE_STATE_FULL` | 6 |
| `CHARGE_STATE_FAILED` | 7 |
| `CHARGE_STATE_CANCELLED` | 8 |
| `CHARGE_STATE_PAUSED` | 9 |

## `rpcs/exploration.proto`

包：`automsgs.rpcs.exploration`。7 个消息、1 个枚举。

(msg-automsgs-rpcs-exploration-exploreoptions)=
### ExploreOptions

完整名 `automsgs.rpcs.exploration.ExploreOptions`；定义于 `rpcs/exploration.proto:58`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `maximum_linear_speed` | `float` | optional | 探索时最大线速度，米每秒 † |
| 2 | `maximum_angular_speed` | `float` | optional | 探索时最大角速度，弧度每秒 † |
| 3 | `timeout_seconds` | `float` | optional | 超时时间，秒；0 表示不设 † |
| 4 | `coverage_target` | `float` | optional | 0..1 |
| 5 | `enable_mapping` | `bool` | — | 探索时是否同时建图 † |

(msg-automsgs-rpcs-exploration-explorerequest)=
### ExploreRequest

完整名 `automsgs.rpcs.exploration.ExploreRequest`；定义于 `rpcs/exploration.proto:66`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |
| 3 | `area` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | — | 探索区域多边形 † |
| 4 | `map_name` | `string` | — | 结果地图名 † |
| 5 | `options` | [`ExploreOptions`](rpcs_navigation.md#msg-automsgs-rpcs-exploration-exploreoptions) | — | 探索参数 † |
| 6 | `no_go_areas` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | repeated | 禁行区列表 † |

(msg-automsgs-rpcs-exploration-exploreresponse)=
### ExploreResponse

完整名 `automsgs.rpcs.exploration.ExploreResponse`；定义于 `rpcs/exploration.proto:75`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`ExplorationState`](rpcs_navigation.md#msg-automsgs-rpcs-exploration-explorationstate) | — | 探索状态枚举 † |
| 3 | `goal_id` | `string` | — | 对应任务标识 † |
| 4 | `current_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 机器人当前位姿 † |
| 5 | `explored_area_m2` | `float` | optional | 已探索面积，平方米 † |
| 6 | `progress` | `float` | optional | 0..1 |
| 7 | `frontier_count` | `int32` | — | 当前前沿数量 † |
| 8 | `map_name` | `string` | — | 地图名 † |
| 9 | `detail` | `string` | — | 状态说明 † |
| 10 | `active` | `bool` | — | 是否仍在探索 † |

(msg-automsgs-rpcs-exploration-goalrequest)=
### GoalRequest

完整名 `automsgs.rpcs.exploration.GoalRequest`；定义于 `rpcs/exploration.proto:88`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 要操作的目标标识；空表示当前目标 † |

(msg-automsgs-rpcs-exploration-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.exploration.GetStatusRequest`；定义于 `rpcs/exploration.proto:92`。

该消息没有字段。

(msg-automsgs-rpcs-exploration-setarearequest)=
### SetAreaRequest

完整名 `automsgs.rpcs.exploration.SetAreaRequest`；定义于 `rpcs/exploration.proto:94`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 任务标识 † |
| 2 | `area` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | — | 新的探索区域多边形 † |
| 3 | `no_go_areas` | [`automsgs.msgs.geometry_msgs.Polygon`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygon) | repeated | 禁行区列表 † |

(msg-automsgs-rpcs-exploration-savemaprequest)=
### SaveMapRequest

完整名 `automsgs.rpcs.exploration.SaveMapRequest`；定义于 `rpcs/exploration.proto:100`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 任务标识 † |
| 2 | `map_name` | `string` | — | 保存用的地图名 † |

(msg-automsgs-rpcs-exploration-explorationstate)=
### 枚举 ExplorationState

完整名 `automsgs.rpcs.exploration.ExplorationState`；定义于 `rpcs/exploration.proto:47`。

| 值 | 数值 |
|---|---|
| `EXPLORATION_STATE_UNKNOWN` | 0 |
| `EXPLORATION_STATE_IDLE` | 1 |
| `EXPLORATION_STATE_PLANNING` | 2 |
| `EXPLORATION_STATE_EXPLORING` | 3 |
| `EXPLORATION_STATE_PAUSED` | 4 |
| `EXPLORATION_STATE_COMPLETED` | 5 |
| `EXPLORATION_STATE_FAILED` | 6 |
| `EXPLORATION_STATE_CANCELLED` | 7 |

## `rpcs/follow.proto`

包：`automsgs.rpcs.follow`。5 个消息、2 个枚举。

(msg-automsgs-rpcs-follow-followoptions)=
### FollowOptions

完整名 `automsgs.rpcs.follow.FollowOptions`；定义于 `rpcs/follow.proto:65`。

Optional per-goal attributes. Unset fields use implementation defaults.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `desired_distance_m` | `float` | optional | Desired follow distance in meters. Unset/0 = implementation default. |

(msg-automsgs-rpcs-follow-followrequest)=
### FollowRequest

完整名 `automsgs.rpcs.follow.FollowRequest`；定义于 `rpcs/follow.proto:70`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |
| 3 | `target_type` | [`FollowTargetType`](rpcs_navigation.md#msg-automsgs-rpcs-follow-followtargettype) | — | 跟随目标类型枚举 † |
| 4 | `target_id` | `string` | — | Empty = implementation selects a target (e.g. nearest person). |
| 5 | `hint_pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | Optional pose hint to help lock the target. |
| 6 | `options` | [`FollowOptions`](rpcs_navigation.md#msg-automsgs-rpcs-follow-followoptions) | — | 跟随参数 † |

(msg-automsgs-rpcs-follow-goalrequest)=
### GoalRequest

完整名 `automsgs.rpcs.follow.GoalRequest`；定义于 `rpcs/follow.proto:82`。

Shared by Pause / Resume / Cancel. Empty goal_id = current goal.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 要操作的目标标识；空表示当前目标 † |

(msg-automsgs-rpcs-follow-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.follow.GetStatusRequest`；定义于 `rpcs/follow.proto:86`。

该消息没有字段。

(msg-automsgs-rpcs-follow-followresponse)=
### FollowResponse

完整名 `automsgs.rpcs.follow.FollowResponse`；定义于 `rpcs/follow.proto:89`。

Stream element and GetStatus snapshot.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`FollowState`](rpcs_navigation.md#msg-automsgs-rpcs-follow-followstate) | — | 跟随状态枚举 † |
| 4 | `goal_id` | `string` | — | 对应任务标识 † |
| 5 | `target_type` | [`FollowTargetType`](rpcs_navigation.md#msg-automsgs-rpcs-follow-followtargettype) | — | 跟随目标类型 † |
| 6 | `target_id` | `string` | — | 被跟随目标的标识 † |
| 7 | `distance_m` | `float` | — | Distance to target in meters; unknown may be 0. |
| 8 | `active` | `bool` | — | True while state is ACQUIRING, FOLLOWING, LOST_TARGET, or PAUSED. |
| 9 | `message` | `string` | — | 状态说明 † |

保留字段：`3`。

(msg-automsgs-rpcs-follow-followtargettype)=
### 枚举 FollowTargetType

完整名 `automsgs.rpcs.follow.FollowTargetType`；定义于 `rpcs/follow.proto:45`。

| 值 | 数值 |
|---|---|
| `FOLLOW_TARGET_TYPE_UNKNOWN` | 0 |
| `FOLLOW_TARGET_TYPE_PERSON` | 1 |
| `FOLLOW_TARGET_TYPE_OBJECT` | 2 |
| `FOLLOW_TARGET_TYPE_VEHICLE` | 3 |
| `FOLLOW_TARGET_TYPE_CUSTOM` | 4 |

(msg-automsgs-rpcs-follow-followstate)=
### 枚举 FollowState

完整名 `automsgs.rpcs.follow.FollowState`；定义于 `rpcs/follow.proto:53`。

| 值 | 数值 |
|---|---|
| `FOLLOW_STATE_UNKNOWN` | 0 |
| `FOLLOW_STATE_IDLE` | 1 |
| `FOLLOW_STATE_ACQUIRING` | 2 |
| `FOLLOW_STATE_FOLLOWING` | 3 |
| `FOLLOW_STATE_LOST_TARGET` | 4 |
| `FOLLOW_STATE_FAILED` | 5 |
| `FOLLOW_STATE_CANCELLED` | 6 |
| `FOLLOW_STATE_PAUSED` | 7 |

## `rpcs/localization.proto`

包：`automsgs.rpcs.localization`。5 个消息、1 个枚举。

(msg-automsgs-rpcs-localization-localizationstatus)=
### LocalizationStatus

完整名 `automsgs.rpcs.localization.LocalizationStatus`；定义于 `rpcs/localization.proto:46`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`LocalizationState`](rpcs_navigation.md#msg-automsgs-rpcs-localization-localizationstate) | — | 定位状态枚举 † |
| 3 | `map_id` | `string` | — | 当前地图标识 † |
| 4 | `detail` | `string` | — | 状态说明 † |
| 5 | `confidence` | `float` | optional | Unset = unknown. Typical range [0, 1]. |

(msg-automsgs-rpcs-localization-getposerequest)=
### GetPoseRequest

完整名 `automsgs.rpcs.localization.GetPoseRequest`；定义于 `rpcs/localization.proto:55`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_frame_id` | `string` | — | Empty = default map frame. |

(msg-automsgs-rpcs-localization-getposeresponse)=
### GetPoseResponse

完整名 `automsgs.rpcs.localization.GetPoseResponse`；定义于 `rpcs/localization.proto:60`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovariance`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariance) | — | header + pose + covariance (length 0 or 36). |
| 3 | `confidence` | `float` | optional | 定位置信度，取自定位反馈的 localization_quality；0 表示未知 † |

(msg-automsgs-rpcs-localization-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.localization.GetStatusRequest`；定义于 `rpcs/localization.proto:67`。

该消息没有字段。

(msg-automsgs-rpcs-localization-setinitialposerequest)=
### SetInitialPoseRequest

完整名 `automsgs.rpcs.localization.SetInitialPoseRequest`；定义于 `rpcs/localization.proto:69`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovariance`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariance) | — | Seed pose; set pose.pose.header.frame_id (e.g. map) and covariance. |
| 2 | `map_id` | `string` | — | Empty = current map from MapService. |

(msg-automsgs-rpcs-localization-localizationstate)=
### 枚举 LocalizationState

完整名 `automsgs.rpcs.localization.LocalizationState`；定义于 `rpcs/localization.proto:39`。

| 值 | 数值 |
|---|---|
| `LOCALIZATION_STATE_UNKNOWN` | 0 |
| `LOCALIZATION_STATE_LOCALIZED` | 1 |
| `LOCALIZATION_STATE_LOST` | 2 |
| `LOCALIZATION_STATE_INITIALIZING` | 3 |

## `rpcs/mapping.proto`

包：`automsgs.rpcs.mapping`。17 个消息、1 个枚举。

(msg-automsgs-rpcs-mapping-startmappingrequest)=
### StartMappingRequest

完整名 `automsgs.rpcs.mapping.StartMappingRequest`；定义于 `rpcs/mapping.proto:62`。

Session

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `map_name` | `string` | — | 新地图名 † |
| 3 | `goal_id` | `string` | — | Optional client-defined id (echoed in MappingStatus.goal_id). |

(msg-automsgs-rpcs-mapping-finishmappingrequest)=
### FinishMappingRequest

完整名 `automsgs.rpcs.mapping.FinishMappingRequest`；定义于 `rpcs/mapping.proto:69`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | Empty = current mapping session. |
| 2 | `persist` | `bool` | — | If true, persist the map before returning to idle. |

(msg-automsgs-rpcs-mapping-finishmappingresponse)=
### FinishMappingResponse

完整名 `automsgs.rpcs.mapping.FinishMappingResponse`；定义于 `rpcs/mapping.proto:76`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `map_identifier` | `string` | — | 服务端分配的地图标识 † |

(msg-automsgs-rpcs-mapping-cancelmappingrequest)=
### CancelMappingRequest

完整名 `automsgs.rpcs.mapping.CancelMappingRequest`；定义于 `rpcs/mapping.proto:81`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | Empty = cancel current mapping session. |

(msg-automsgs-rpcs-mapping-getmappingstatusrequest)=
### GetMappingStatusRequest

完整名 `automsgs.rpcs.mapping.GetMappingStatusRequest`；定义于 `rpcs/mapping.proto:86`。

该消息没有字段。

(msg-automsgs-rpcs-mapping-mappingstatus)=
### MappingStatus

完整名 `automsgs.rpcs.mapping.MappingStatus`；定义于 `rpcs/mapping.proto:88`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`MappingState`](rpcs_navigation.md#msg-automsgs-rpcs-mapping-mappingstate) | — | 建图状态枚举 † |
| 3 | `goal_id` | `string` | — | 对应任务标识 † |
| 4 | `map_identifier` | `string` | — | 地图标识 † |
| 5 | `map_name` | `string` | — | 地图名 † |
| 6 | `detail` | `string` | — | 状态说明 † |
| 7 | `progress` | `float` | optional | Unset = unknown. Optional coverage / save progress in [0, 1]. |

(msg-automsgs-rpcs-mapping-mapsummary)=
### MapSummary

完整名 `automsgs.rpcs.mapping.MapSummary`；定义于 `rpcs/mapping.proto:103`。

Storage

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_identifier` | `string` | — | 地图标识 † |
| 2 | `name` | `string` | — | 地图名 † |
| 3 | `resolution` | `float` | — | 每格边长，米 † |
| 4 | `width` | `uint32` | — | 列数 † |
| 5 | `height` | `uint32` | — | 行数 † |
| 6 | `is_current` | `bool` | — | 是否当前加载的地图 † |

(msg-automsgs-rpcs-mapping-listmapsrequest)=
### ListMapsRequest

完整名 `automsgs.rpcs.mapping.ListMapsRequest`；定义于 `rpcs/mapping.proto:112`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |

(msg-automsgs-rpcs-mapping-listmapsresponse)=
### ListMapsResponse

完整名 `automsgs.rpcs.mapping.ListMapsResponse`；定义于 `rpcs/mapping.proto:116`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `maps` | [`MapSummary`](rpcs_navigation.md#msg-automsgs-rpcs-mapping-mapsummary) | repeated | 地图摘要列表 † |

(msg-automsgs-rpcs-mapping-getmaprequest)=
### GetMapRequest

完整名 `automsgs.rpcs.mapping.GetMapRequest`；定义于 `rpcs/mapping.proto:121`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_identifier` | `string` | — | Prefer map_identifier; map_name is alias when identifier is empty. |
| 2 | `map_name` | `string` | — | 地图名 † |

(msg-automsgs-rpcs-mapping-getmapresponse)=
### GetMapResponse

完整名 `automsgs.rpcs.mapping.GetMapResponse`；定义于 `rpcs/mapping.proto:127`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `map` | [`automsgs.msgs.map_msgs.OccupancyGrid`](map.md#msg-automsgs-msgs-map-msgs-occupancygrid) | — | 占据栅格 † |

(msg-automsgs-rpcs-mapping-getmapmetadatarequest)=
### GetMapMetadataRequest

完整名 `automsgs.rpcs.mapping.GetMapMetadataRequest`；定义于 `rpcs/mapping.proto:132`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_identifier` | `string` | — | 地图标识 † |
| 2 | `map_name` | `string` | — | 地图名；标识为空时按名字查 † |

(msg-automsgs-rpcs-mapping-getmapmetadataresponse)=
### GetMapMetadataResponse

完整名 `automsgs.rpcs.mapping.GetMapMetadataResponse`；定义于 `rpcs/mapping.proto:137`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `metadata` | [`automsgs.msgs.map_msgs.MapMetaData`](map.md#msg-automsgs-msgs-map-msgs-mapmetadata) | — | 分辨率、尺寸与原点 † |
| 3 | `map_identifier` | `string` | — | 地图标识 † |

(msg-automsgs-rpcs-mapping-savemaprequest)=
### SaveMapRequest

完整名 `automsgs.rpcs.mapping.SaveMapRequest`；定义于 `rpcs/mapping.proto:143`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `map_identifier` | `string` | — | 已有地图标识；空表示新建 † |
| 3 | `map_name` | `string` | — | 地图名 † |
| 4 | `map` | [`automsgs.msgs.map_msgs.OccupancyGrid`](map.md#msg-automsgs-msgs-map-msgs-occupancygrid) | — | Empty grid = save current SLAM / active map buffer. |

(msg-automsgs-rpcs-mapping-savemapresponse)=
### SaveMapResponse

完整名 `automsgs.rpcs.mapping.SaveMapResponse`；定义于 `rpcs/mapping.proto:151`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `map_identifier` | `string` | — | 地图标识 † |

(msg-automsgs-rpcs-mapping-deletemaprequest)=
### DeleteMapRequest

完整名 `automsgs.rpcs.mapping.DeleteMapRequest`；定义于 `rpcs/mapping.proto:156`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_identifier` | `string` | — | 要删除的地图标识 † |

(msg-automsgs-rpcs-mapping-setcurrentmaprequest)=
### SetCurrentMapRequest

完整名 `automsgs.rpcs.mapping.SetCurrentMapRequest`；定义于 `rpcs/mapping.proto:160`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_identifier` | `string` | — | 要设为当前地图的标识 † |

(msg-automsgs-rpcs-mapping-mappingstate)=
### 枚举 MappingState

完整名 `automsgs.rpcs.mapping.MappingState`；定义于 `rpcs/mapping.proto:49`。

| 值 | 数值 |
|---|---|
| `MAPPING_STATE_UNKNOWN` | 0 |
| `MAPPING_STATE_IDLE` | 1 |
| `MAPPING_STATE_MAPPING` | 2 |
| `MAPPING_STATE_SAVING` | 3 |
| `MAPPING_STATE_FAILED` | 4 |
| `MAPPING_STATE_CANCELLED` | 5 |

## `rpcs/navigation.proto`

包：`automsgs.rpcs.navigation`。5 个消息、1 个枚举。

(msg-automsgs-rpcs-navigation-navigateoptions)=
### NavigateOptions

完整名 `automsgs.rpcs.navigation.NavigateOptions`；定义于 `rpcs/navigation.proto:62`。

Optional per-goal attributes. Unset fields use implementation defaults.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `maximum_linear_speed` | `float` | optional | m/s |
| 2 | `goal_position_tolerance_meters` | `float` | optional | 到点位置容差，米；未设置时用控制器配置 † |
| 3 | `goal_heading_tolerance_radians` | `float` | optional | 到点朝向容差，弧度；未设置时用控制器配置 † |
| 4 | `maximum_angular_speed` | `float` | optional | rad/s |
| 5 | `timeout_seconds` | `float` | optional | 0/unset = default |

(msg-automsgs-rpcs-navigation-navigaterequest)=
### NavigateRequest

完整名 `automsgs.rpcs.navigation.NavigateRequest`；定义于 `rpcs/navigation.proto:70`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间；waypoints 各自带时间与坐标系 † |
| 2 | `goal_id` | `string` | — | 任务标识；用于幂等去重与取消、查询 † |
| 3 | `waypoints` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | Ordered waypoints (size 1 = single goal). Must be non-empty. |
| 4 | `options` | [`NavigateOptions`](rpcs_navigation.md#msg-automsgs-rpcs-navigation-navigateoptions) | — | 本次目标的可选覆盖参数 † |

(msg-automsgs-rpcs-navigation-navigateresponse)=
### NavigateResponse

完整名 `automsgs.rpcs.navigation.NavigateResponse`；定义于 `rpcs/navigation.proto:79`。

Stream element and GetStatus snapshot.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`NavigationState`](rpcs_navigation.md#msg-automsgs-rpcs-navigation-navigationstate) | — | 导航状态枚举 † |
| 3 | `goal_id` | `string` | — | 对应任务标识 † |
| 4 | `current_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 机器人当前位姿 † |
| 5 | `remaining_distance_meters` | `float` | optional | 剩余路径长度，米 † |
| 6 | `estimated_time_remaining_seconds` | `float` | optional | 预计剩余时间，秒；桥接当前没有填，读到的是未设置 † |
| 7 | `waypoint_index` | `int32` | — | 当前航点序号 † |
| 8 | `number_of_waypoints` | `int32` | — | 本次目标的航点总数 † |

(msg-automsgs-rpcs-navigation-goalrequest)=
### GoalRequest

完整名 `automsgs.rpcs.navigation.GoalRequest`；定义于 `rpcs/navigation.proto:91`。

Shared by Pause / Resume / Replan / Cancel. Empty goal_id = current goal.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 要操作的目标标识；空表示当前目标 † |

(msg-automsgs-rpcs-navigation-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.navigation.GetStatusRequest`；定义于 `rpcs/navigation.proto:95`。

该消息没有字段。

(msg-automsgs-rpcs-navigation-navigationstate)=
### 枚举 NavigationState

完整名 `automsgs.rpcs.navigation.NavigationState`；定义于 `rpcs/navigation.proto:50`。

| 值 | 数值 |
|---|---|
| `NAVIGATION_STATE_UNKNOWN` | 0 |
| `NAVIGATION_STATE_IDLE` | 1 |
| `NAVIGATION_STATE_PLANNING` | 2 |
| `NAVIGATION_STATE_RUNNING` | 3 |
| `NAVIGATION_STATE_PAUSED` | 4 |
| `NAVIGATION_STATE_ARRIVED` | 5 |
| `NAVIGATION_STATE_FAILED` | 6 |
| `NAVIGATION_STATE_CANCELLED` | 7 |

## `rpcs/teleop.proto`

包：`automsgs.rpcs.teleop`。9 个消息、2 个枚举。

(msg-automsgs-rpcs-teleop-velocityoptions)=
### VelocityOptions

完整名 `automsgs.rpcs.teleop.VelocityOptions`；定义于 `rpcs/teleop.proto:76`。

Options for continuous Velocity sessions.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `maximum_linear_speed` | `float` | optional | m/s |
| 2 | `maximum_angular_speed` | `float` | optional | rad/s |
| 3 | `watchdog_timeout_seconds` | `float` | optional | No TWIST within this many seconds → auto STOP. 0/unset = default. |
| 4 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查，速度原样下发；只用于调试 † |

(msg-automsgs-rpcs-teleop-relativeoptions)=
### RelativeOptions

完整名 `automsgs.rpcs.teleop.RelativeOptions`；定义于 `rpcs/teleop.proto:85`。

Options for DriveOnHeading / BackUp / Spin.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `maximum_linear_speed` | `float` | optional | m/s |
| 2 | `maximum_angular_speed` | `float` | optional | rad/s |
| 3 | `disable_collision_checks` | `bool` | — | 关闭碰撞检查，速度原样下发；只用于调试 † |
| 4 | `timeout_seconds` | `float` | optional | Overall timeout. 0/unset = default. |
| 5 | `position_tolerance_meters` | `float` | optional | DriveOnHeading / BackUp success band. Unset = implementation default. |
| 6 | `yaw_tolerance_radians` | `float` | optional | Spin success band. Unset = implementation default. |

(msg-automsgs-rpcs-teleop-velocityrequest)=
### VelocityRequest

完整名 `automsgs.rpcs.teleop.VelocityRequest`；定义于 `rpcs/teleop.proto:97`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `command` | [`VelocityCommand`](rpcs_navigation.md#msg-automsgs-rpcs-teleop-velocitycommand) | — | 速度指令 † |
| 3 | `goal_id` | `string` | — | 任务标识 † |
| 4 | `twist` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | Required when command == TWIST. |
| 5 | `options` | [`VelocityOptions`](rpcs_navigation.md#msg-automsgs-rpcs-teleop-velocityoptions) | — | 本次指令的覆盖参数 † |

(msg-automsgs-rpcs-teleop-teleopresponse)=
### TeleopResponse

完整名 `automsgs.rpcs.teleop.TeleopResponse`；定义于 `rpcs/teleop.proto:107`。

Stream element (all teleop RPCs) and GetStatus snapshot.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`TeleopState`](rpcs_navigation.md#msg-automsgs-rpcs-teleop-teleopstate) | — | 遥操状态枚举 † |
| 3 | `goal_id` | `string` | — | 对应任务标识 † |
| 4 | `detail` | `string` | — | 状态说明 † |
| 5 | `remaining_distance_meters` | `float` | optional | 剩余距离，米 † |
| 6 | `remaining_yaw_radians` | `float` | optional | 剩余转角，弧度 † |
| 7 | `current_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 机器人当前位姿 † |
| 8 | `commanded_twist` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 最近一次下发的速度 † |
| 9 | `actual_twist` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 底盘反馈的实际速度 † |

(msg-automsgs-rpcs-teleop-driveonheadingrequest)=
### DriveOnHeadingRequest

完整名 `automsgs.rpcs.teleop.DriveOnHeadingRequest`；定义于 `rpcs/teleop.proto:119`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |
| 3 | `distance_meters` | `float` | — | Prefer >= 0 (forward). For reverse, prefer BackUp. |
| 4 | `options` | [`RelativeOptions`](rpcs_navigation.md#msg-automsgs-rpcs-teleop-relativeoptions) | — | 本次指令的覆盖参数 † |

(msg-automsgs-rpcs-teleop-backuprequest)=
### BackUpRequest

完整名 `automsgs.rpcs.teleop.BackUpRequest`；定义于 `rpcs/teleop.proto:128`。

Nav2-style reverse along current heading. distance_meters must be > 0.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |
| 3 | `distance_meters` | `float` | — | 后退距离，米 † |
| 4 | `options` | [`RelativeOptions`](rpcs_navigation.md#msg-automsgs-rpcs-teleop-relativeoptions) | — | 本次指令的覆盖参数 † |

(msg-automsgs-rpcs-teleop-spinrequest)=
### SpinRequest

完整名 `automsgs.rpcs.teleop.SpinRequest`；定义于 `rpcs/teleop.proto:135`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |
| 3 | `target_yaw_radians` | `float` | — | Positive = CCW (ROS REP-103). |
| 4 | `options` | [`RelativeOptions`](rpcs_navigation.md#msg-automsgs-rpcs-teleop-relativeoptions) | — | 本次指令的覆盖参数 † |

(msg-automsgs-rpcs-teleop-goalrequest)=
### GoalRequest

完整名 `automsgs.rpcs.teleop.GoalRequest`；定义于 `rpcs/teleop.proto:144`。

Shared by Pause / Resume / Cancel. Empty goal_id = current goal.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 要操作的目标标识；空表示当前目标 † |

(msg-automsgs-rpcs-teleop-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.teleop.GetStatusRequest`；定义于 `rpcs/teleop.proto:148`。

该消息没有字段。

(msg-automsgs-rpcs-teleop-teleopstate)=
### 枚举 TeleopState

完整名 `automsgs.rpcs.teleop.TeleopState`；定义于 `rpcs/teleop.proto:54`。

| 值 | 数值 | 说明 |
|---|---|---|
| `TELEOP_STATE_UNKNOWN` | 0 | — |
| `TELEOP_STATE_IDLE` | 1 | — |
| `TELEOP_STATE_ACTIVE` | 2 | — |
| `TELEOP_STATE_TIMEOUT` | 3 | — |
| `TELEOP_STATE_REJECTED` | 4 | — |
| `TELEOP_STATE_SUCCEEDED` | 5 | — |
| `TELEOP_STATE_CANCELLED` | 6 | — |
| `TELEOP_STATE_FAILED` | 7 | Motion aborted after accept (collision, hardware, internal error). |
| `TELEOP_STATE_PAUSED` | 8 | Relative goals only; stream stays open until Resume / Cancel / terminal. |

(msg-automsgs-rpcs-teleop-velocitycommand)=
### 枚举 VelocityCommand

完整名 `automsgs.rpcs.teleop.VelocityCommand`；定义于 `rpcs/teleop.proto:68`。

| 值 | 数值 |
|---|---|
| `VELOCITY_COMMAND_UNKNOWN` | 0 |
| `VELOCITY_COMMAND_START` | 1 |
| `VELOCITY_COMMAND_STOP` | 2 |
| `VELOCITY_COMMAND_TWIST` | 3 |

## 小结

本页共 53 个消息、9 个枚举（62 个枚举值）、164 个字段；37 个字段在 proto 里有注释，另有 127 个字段的说明来自 notes 登记，合计 164 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
