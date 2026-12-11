# 感知结果与诊断

覆盖 28 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/diagnostic_msgs/diagnostic_array.proto`

包：`automsgs.msgs.diagnostic_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-diagnostic-msgs-diagnosticarray)=
### DiagnosticArray

完整名 `automsgs.msgs.diagnostic_msgs.DiagnosticArray`；定义于 `msgs/diagnostic_msgs/diagnostic_array.proto:23`。

This message is used to send diagnostic information about the state of the robot.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Header for timestamp. |
| 2 | `status` | [`DiagnosticStatus`](vision.md#msg-automsgs-msgs-diagnostic-msgs-diagnosticstatus) | repeated | An array of components being reported on. |

## `msgs/diagnostic_msgs/diagnostic_status.proto`

包：`automsgs.msgs.diagnostic_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-diagnostic-msgs-diagnosticstatus)=
### DiagnosticStatus

完整名 `automsgs.msgs.diagnostic_msgs.DiagnosticStatus`；定义于 `msgs/diagnostic_msgs/diagnostic_status.proto:22`。

This message holds the status of an individual component of the robot.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `level` | [`Level`](vision.md#msg-automsgs-msgs-diagnostic-msgs-diagnosticstatus-level) | — | Level of operation enumerated above. |
| 2 | `name` | `string` | — | A description of the test/component reporting. |
| 3 | `message` | `string` | — | A description of the status. |
| 4 | `hardware_id` | `string` | — | A hardware unique string. |
| 5 | `values` | [`KeyValue`](vision.md#msg-automsgs-msgs-diagnostic-msgs-keyvalue) | repeated | An array of values associated with the status. |

(msg-automsgs-msgs-diagnostic-msgs-diagnosticstatus-level)=
### 枚举 Level

完整名 `automsgs.msgs.diagnostic_msgs.DiagnosticStatus.Level`；定义于 `msgs/diagnostic_msgs/diagnostic_status.proto:24`。

Possible levels of operations.

| 值 | 数值 |
|---|---|
| `OK` | 0 |
| `WARN` | 1 |
| `ERROR` | 2 |
| `STALE` | 3 |

## `msgs/diagnostic_msgs/key_value.proto`

包：`automsgs.msgs.diagnostic_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-diagnostic-msgs-keyvalue)=
### KeyValue

完整名 `automsgs.msgs.diagnostic_msgs.KeyValue`；定义于 `msgs/diagnostic_msgs/key_value.proto:20`。

A labeled string value used in diagnostic status.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `key` | `string` | — | What to label this value when viewing. |
| 2 | `value` | `string` | — | A value to track over time. |

## `msgs/people_msgs/position_measurement.proto`

包：`automsgs.msgs.people_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-people-msgs-positionmeasurement)=
### PositionMeasurement

完整名 `automsgs.msgs.people_msgs.PositionMeasurement`；定义于 `msgs/people_msgs/position_measurement.proto:5`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 测量时间与坐标系 † |
| 2 | `name` | `string` | — | 人名或标签 † |
| 3 | `object_id` | `string` | — | 目标标识 † |
| 4 | `pos` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 位置，米 † |
| 5 | `reliability` | `double` | — | 可靠度，0 到 1 † |
| 6 | `covariance` | `double` | repeated | 9 |
| 7 | `initialization` | `int32` | — | 初始化标志，含义由生产者约定，仓库内没有读取方 † |

## `msgs/people_msgs/position_measurement_array.proto`

包：`automsgs.msgs.people_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-people-msgs-positionmeasurementarray)=
### PositionMeasurementArray

完整名 `automsgs.msgs.people_msgs.PositionMeasurementArray`；定义于 `msgs/people_msgs/position_measurement_array.proto:5`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 测量时间与坐标系 † |
| 2 | `people` | [`PositionMeasurement`](vision.md#msg-automsgs-msgs-people-msgs-positionmeasurement) | repeated | 人员位置列表 † |
| 3 | `cooccurrence` | `float` | repeated | 共现矩阵，按行展开 † |

## `msgs/status_msgs/status_msgs.proto`

包：`automsgs.msgs.status_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-status-msgs-statuspb)=
### StatusPb

完整名 `automsgs.msgs.status_msgs.StatusPb`；定义于 `msgs/status_msgs/status_msgs.proto:324`。

Generic status wrapper (aligned with apollo.common.StatusPb). Shares StatusCode with automsgs.rpcs.common.Status (RPC uses field names code / message; this type keeps error_code / msg for internal msgs).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | [`StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |
| 2 | `msg` | `string` | — | 状态说明 † |

(msg-automsgs-msgs-status-msgs-statuscode)=
### 枚举 StatusCode

完整名 `automsgs.msgs.status_msgs.StatusCode`；定义于 `msgs/status_msgs/status_msgs.proto:27`。

Unified status / result codes for msgs (StatusPb) and RPCs (rpcs.common.Status). Layout (declaration order): 1) Thin codes  — for rpcs.common.Status (and OK/UNKNOWN) 2) Fine codes  — for internal StatusPb diagnostics Naming: no global CODE_/RPC_ prefix; <DOMAIN>_*; cancel spelling CANCELLED. Ranges & phases: docs/superpowers/specs/2026-08-15-status-code-structure-design.md

| 值 | 数值 | 说明 |
|---|---|---|
| | | **(1) THIN CODES — use in rpcs.common.Status** |
| `OK` | 0 | Success / unset (RPC Status.code: success = 0). |
| `UNKNOWN` | 1 | — |
| | | **Thin: common (2-99)** |
| `INVALID_ARGUMENT` | 2 | — |
| `UNAVAILABLE` | 3 | — |
| `DEADLINE_EXCEEDED` | 4 | — |
| `ABORTED` | 5 | — |
| `INTERNAL` | 6 | — |
| `NOT_FOUND` | 7 | — |
| `ALREADY_EXISTS` | 8 | — |
| `PERMISSION_DENIED` | 9 | — |
| | | **Thin: navigation (100-199)** |
| `NAVIGATION_GOAL_REJECTED` | 100 | — |
| `NAVIGATION_PATH_BLOCKED` | 101 | — |
| `NAVIGATION_TIMEOUT` | 102 | — |
| `NAVIGATION_CANCELLED` | 103 | — |
| `NAVIGATION_NO_PATH` | 104 | — |
| `NAVIGATION_BUSY` | 105 | — |
| | | **Thin: vehicle (200-299)** |
| `VEHICLE_LOW_BATTERY` | 200 | — |
| `VEHICLE_FAULT` | 201 | — |
| `VEHICLE_BUSY` | 202 | — |
| `VEHICLE_OFFLINE` | 203 | — |
| | | **Thin: task surface (300-399) — distinct from fine TASK_* (9000+)** |
| `TASK_NOT_FOUND` | 300 | — |
| `TASK_ALREADY_RUNNING` | 301 | — |
| `TASK_CANCELLED` | 302 | — |
| `TASK_FAILED` | 303 | — |
| | | **Thin: speech (400-499)** |
| `SPEECH_SYNTHESIS_FAILED` | 400 | — |
| `SPEECH_RECOGNITION_FAILED` | 401 | — |
| `SPEECH_TIMEOUT` | 402 | — |
| `SPEECH_LANGUAGE_NOT_SUPPORTED` | 403 | — |
| | | **Thin: charge / 回充 (500-599)** |
| `CHARGING_DOCK_NOT_FOUND` | 500 | — |
| `CHARGING_DOCK_FAILED` | 501 | — |
| `CHARGING_ALREADY_DOCKED` | 502 | — |
| `CHARGING_ALREADY_UNDOCKED` | 503 | — |
| `CHARGING_BUSY` | 504 | — |
| `CHARGING_CANCELLED` | 505 | — |
| `CHARGING_TIMEOUT` | 506 | — |
| `CHARGING_NOT_READY` | 507 | — |
| `CHARGING_DOCK_NOT_VALID` | 508 | — |
| `CHARGING_FAILED_TO_STAGE` | 509 | — |
| `CHARGING_FAILED_TO_DETECT` | 510 | — |
| `CHARGING_FAILED_TO_CONTROL` | 511 | — |
| `CHARGING_FAILED_TO_CHARGE` | 512 | — |
| | | **Thin: map storage (600-699) — distinct from fine MAP_* (7000+)** |
| `MAP_NOT_FOUND` | 600 | — |
| `MAP_SAVE_FAILED` | 601 | — |
| `MAP_LOAD_FAILED` | 602 | — |
| `MAP_INVALID` | 603 | — |
| | | **Thin: sensor (700-799)** |
| `SENSOR_NOT_FOUND` | 700 | — |
| `SENSOR_UNAVAILABLE` | 701 | — |
| `SENSOR_TIMEOUT` | 702 | — |
| `SENSOR_BUSY` | 703 | — |
| `SENSOR_INVALID_PARAMETER` | 704 | — |
| `SENSOR_SAVE_FAILED` | 705 | — |
| `SENSOR_LOAD_FAILED` | 706 | — |
| `SENSOR_RECORD_FAILED` | 707 | — |
| `SENSOR_CANCELLED` | 708 | — |
| | | **Thin: localization RPC (800-899) — distinct from fine LOCALIZATION_* (3000+)** |
| `LOCALIZATION_LOST` | 800 | LOCALIZATION_NOT_READY remains 3002 (fine); thin uses UNAVAILABLE at 801. |
| `LOCALIZATION_UNAVAILABLE` | 801 | — |
| `LOCALIZATION_INVALID_POSE` | 802 | — |
| `LOCALIZATION_BUSY` | 803 | — |
| | | **Thin: follow (900-999)** |
| `FOLLOW_TARGET_NOT_FOUND` | 900 | — |
| `FOLLOW_FAILED` | 901 | — |
| `FOLLOW_BUSY` | 902 | — |
| `FOLLOW_CANCELLED` | 903 | — |
| | | **Fine: control (1000-1099)** |
| `CONTROL_ERROR` | 1000 | — |
| `CONTROL_INIT_ERROR` | 1001 | — |
| `CONTROL_COMPUTE_ERROR` | 1002 | — |
| `CONTROL_ESTOP_ERROR` | 1003 | — |
| `CONTROL_CANCELLED` | 1010 | — |
| `CONTROL_TF_ERROR` | 1011 | — |
| `CONTROL_INVALID_PATH` | 1012 | — |
| `CONTROL_NO_VALID_CMD` | 1013 | — |
| `CONTROL_COLLISION` | 1014 | — |
| `CONTROL_OSCILLATION` | 1015 | — |
| `CONTROL_ROBOT_STUCK` | 1016 | — |
| `CONTROL_MISSED_GOAL` | 1017 | — |
| `CONTROL_MISSED_PATH` | 1018 | — |
| `CONTROL_BLOCKED_GOAL` | 1019 | — |
| `CONTROL_BLOCKED_PATH` | 1020 | — |
| `CONTROL_PATIENCE_EXCEEDED` | 1021 | — |
| `CONTROL_FAILED_TO_MAKE_PROGRESS` | 1022 | — |
| `CONTROL_CONTROLLER_TIMED_OUT` | 1023 | — |
| `CONTROL_INVALID_PLUGIN` | 1024 | — |
| `CONTROL_NOT_INITIALIZED` | 1025 | — |
| `CONTROL_INTERNAL_ERROR` | 1026 | — |
| `CONTROL_STOPPED` | 1027 | — |
| `CONTROL_UNKNOWN` | 1099 | — |
| | | **Thin: mapping process (1100-1199) — distinct from MAP_* storage 600 / fine 7000** |
| `MAPPING_BUSY` | 1100 | — |
| `MAPPING_NOT_RUNNING` | 1101 | — |
| `MAPPING_FAILED` | 1102 | — |
| | | **Thin: teleop (1200-1299)** |
| `TELEOP_BUSY` | 1200 | — |
| `TELEOP_REJECTED` | 1201 | — |
| `TELEOP_TIMEOUT` | 1202 | — |
| `TELEOP_CANCELLED` | 1203 | — |
| `TELEOP_COLLISION` | 1204 | — |
| `TELEOP_NOT_READY` | 1205 | — |
| | | **Thin: exploration (1300-1399)** |
| `EXPLORATION_BUSY` | 1300 | — |
| `EXPLORATION_CANCELLED` | 1301 | — |
| `EXPLORATION_FAILED` | 1302 | — |
| `EXPLORATION_NO_AREA` | 1303 | — |
| `EXPLORATION_SAVE_FAILED` | 1304 | — |
| `EXPLORATION_NOT_RUNNING` | 1305 | — |
| | | **Thin: system (2000-2099)** |
| `SYSTEM_NOT_READY` | 2000 | — |
| `SYSTEM_ESTOP` | 2001 | — |
| `SYSTEM_HARDWARE_FAULT` | 2002 | — |
| `SYSTEM_ESTOP_CLEAR_DENIED` | 2003 | — |
| | | **Fine: localization / transform (3000+)** |
| `LOCALIZATION_ERROR` | 3000 | — |
| `LOCALIZATION_TF_ERROR` | 3001 | — |
| `LOCALIZATION_NOT_READY` | 3002 | — |
| | | **Fine: recovery (4000+)** |
| `RECOVERY_ERROR` | 4000 | — |
| `RECOVERY_CANCELLED` | 4001 | — |
| `RECOVERY_TIMEOUT` | 4002 | — |
| `RECOVERY_TF_ERROR` | 4003 | — |
| `RECOVERY_NOT_INITIALIZED` | 4004 | — |
| `RECOVERY_INVALID_PLUGIN` | 4005 | — |
| `RECOVERY_INTERNAL_ERROR` | 4006 | — |
| `RECOVERY_STOPPED` | 4007 | — |
| `RECOVERY_IMPASSABLE` | 4008 | — |
| | | **Fine: recovery behavior primitives (4500+).** |
| `SPIN_ERROR` | 4500 | — |
| `SPIN_TIMEOUT` | 4501 | — |
| `SPIN_TF_ERROR` | 4502 | — |
| `SPIN_COLLISION_AHEAD` | 4503 | — |
| `BACK_UP_ERROR` | 4510 | — |
| `BACK_UP_TIMEOUT` | 4511 | — |
| `BACK_UP_TF_ERROR` | 4512 | — |
| `BACK_UP_INVALID_INPUT` | 4513 | — |
| `BACK_UP_COLLISION_AHEAD` | 4514 | — |
| `DRIVE_ON_HEADING_ERROR` | 4520 | — |
| `DRIVE_ON_HEADING_TIMEOUT` | 4521 | — |
| `DRIVE_ON_HEADING_TF_ERROR` | 4522 | — |
| `DRIVE_ON_HEADING_COLLISION_AHEAD` | 4523 | — |
| `DRIVE_ON_HEADING_INVALID_INPUT` | 4524 | — |
| `ASSISTED_TELEOP_ERROR` | 4530 | — |
| `ASSISTED_TELEOP_TIMEOUT` | 4531 | — |
| `ASSISTED_TELEOP_TF_ERROR` | 4532 | — |
| `WAIT_ERROR` | 4540 | — |
| `WAIT_TIMEOUT` | 4541 | — |
| | | **Fine: planning (6000+)** |
| `PLANNING_ERROR` | 6000 | — |
| `PLANNING_NOT_READY` | 6001 | — |
| `PLANNING_CANCELLED` | 6002 | — |
| `PLANNING_INVALID_START` | 6003 | — |
| `PLANNING_INVALID_GOAL` | 6004 | — |
| `PLANNING_BLOCKED_START` | 6005 | — |
| `PLANNING_BLOCKED_GOAL` | 6006 | — |
| `PLANNING_NO_PATH_FOUND` | 6007 | — |
| `PLANNING_TIMEOUT` | 6008 | — |
| `PLANNING_EMPTY_PATH` | 6009 | — |
| `PLANNING_TF_ERROR` | 6010 | — |
| `PLANNING_NOT_INITIALIZED` | 6011 | — |
| `PLANNING_INVALID_PLUGIN` | 6012 | — |
| `PLANNING_INTERNAL_ERROR` | 6013 | — |
| `PLANNING_START_OUTSIDE_MAP` | 6014 | — |
| `PLANNING_GOAL_OUTSIDE_MAP` | 6015 | — |
| `PLANNING_START_OCCUPIED` | 6016 | — |
| `PLANNING_GOAL_OCCUPIED` | 6017 | — |
| `PLANNING_NO_WAYPOINTS` | 6018 | — |
| `PLANNING_UNKNOWN` | 6099 | — |
| | | **Fine: path smoother (6200+).** |
| `SMOOTHER_ERROR` | 6200 | — |
| `SMOOTHER_INVALID_PLUGIN` | 6201 | — |
| `SMOOTHER_TIMEOUT` | 6202 | — |
| `SMOOTHER_PATH_IN_COLLISION` | 6203 | — |
| `SMOOTHER_FAILED` | 6204 | — |
| `SMOOTHER_INVALID_PATH` | 6205 | — |
| `SMOOTHER_UNKNOWN` | 6299 | — |
| | | **Fine: map / costmap (7000+)** |
| `MAP_ERROR` | 7000 | — |
| `MAP_DATA_ERROR` | 7001 | — |
| `MAP_OUT_OF_MAP` | 7002 | — |
| `MAP_NOT_READY` | 7003 | — |
| | | **Fine: routing (8000+)** |
| `ROUTING_ERROR` | 8000 | — |
| `ROUTING_NOT_READY` | 8001 | — |
| `ROUTING_REQUEST_ERROR` | 8002 | — |
| `ROUTING_RESPONSE_ERROR` | 8003 | — |
| `ROUTING_PATH_INVALID` | 8004 | — |
| | | **Fine: task / behavior-tree navigation (9000+)** |
| `TASK_ERROR` | 9000 | — |
| `TASK_NOT_INITIALIZED` | 9001 | — |
| `TASK_TIMEOUT` | 9002 | — |
| `TASK_BT_CANCELLED` | 9003 | — |
| `TASK_PREEMPTED` | 9004 | — |
| `TASK_BT_LOAD_FAILED` | 9005 | — |
| `TASK_TF_ERROR` | 9006 | — |
| `TASK_INVALID_GOAL` | 9007 | — |
| `TASK_NO_VALID_PATH` | 9008 | — |
| `TASK_PLANNER_FAILED` | 9009 | — |
| `TASK_CONTROLLER_FAILED` | 9010 | — |
| `TASK_SMOOTHER_FAILED` | 9011 | — |
| `TASK_PATH_INVALID` | 9012 | — |
| `TASK_GOAL_CHECKER_FAILED` | 9013 | — |
| `TASK_UNKNOWN` | 9099 | — |
| | | **Fine: waypoint following (9200+).** |
| `WAYPOINTS_ERROR` | 9200 | — |
| `WAYPOINTS_TASK_EXECUTOR_FAILED` | 9201 | — |
| `WAYPOINTS_NO_VALID_WAYPOINTS` | 9202 | — |
| `WAYPOINTS_STOP_ON_MISSED` | 9203 | — |
| `WAYPOINTS_UNKNOWN` | 9299 | — |

## `msgs/vision_msgs/bounding_box2d.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-boundingbox2d)=
### BoundingBox2D

完整名 `automsgs.msgs.vision_msgs.BoundingBox2D`；定义于 `msgs/vision_msgs/bounding_box2d.proto:22`。

2D bounding box that can be rotated about its center.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `center` | [`Pose2D`](vision.md#msg-automsgs-msgs-vision-msgs-pose2d) | — | 2D position and orientation of the bounding box center (pixels, radians). |
| 2 | `size_x` | `double` | — | Size of the bounding box (pixels) relative to the center pose. |
| 3 | `size_y` | `double` | — | 框高度，像素 † |

## `msgs/vision_msgs/bounding_box2d_array.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-boundingbox2darray)=
### BoundingBox2DArray

完整名 `automsgs.msgs.vision_msgs.BoundingBox2DArray`；定义于 `msgs/vision_msgs/bounding_box2d_array.proto:23`。

Array of 2D bounding boxes.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `boxes` | [`BoundingBox2D`](vision.md#msg-automsgs-msgs-vision-msgs-boundingbox2d) | repeated | 二维框列表 † |

## `msgs/vision_msgs/bounding_box3d.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-boundingbox3d)=
### BoundingBox3D

完整名 `automsgs.msgs.vision_msgs.BoundingBox3D`；定义于 `msgs/vision_msgs/bounding_box3d.proto:23`。

3D bounding box positioned and rotated about its center.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `center` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 框中心的位姿（含朝向） † |
| 2 | `size` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 长宽高，米 † |

## `msgs/vision_msgs/bounding_box3d_array.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-boundingbox3darray)=
### BoundingBox3DArray

完整名 `automsgs.msgs.vision_msgs.BoundingBox3DArray`；定义于 `msgs/vision_msgs/bounding_box3d_array.proto:23`。

Array of 3D bounding boxes.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `boxes` | [`BoundingBox3D`](vision.md#msg-automsgs-msgs-vision-msgs-boundingbox3d) | repeated | 三维框列表 † |

## `msgs/vision_msgs/classification.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-classification)=
### Classification

完整名 `automsgs.msgs.vision_msgs.Classification`；定义于 `msgs/vision_msgs/classification.proto:23`。

Classification result without position information.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `results` | [`ObjectHypothesis`](vision.md#msg-automsgs-msgs-vision-msgs-objecthypothesis) | repeated | 分类假设列表 † |

## `msgs/vision_msgs/detection2d.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-detection2d)=
### Detection2D

完整名 `automsgs.msgs.vision_msgs.Detection2D`；定义于 `msgs/vision_msgs/detection2d.proto:24`。

2D detection result.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与图像坐标系 † |
| 2 | `results` | [`ObjectHypothesisWithPose`](vision.md#msg-automsgs-msgs-vision-msgs-objecthypothesiswithpose) | repeated | 类别假设及各自位姿 † |
| 3 | `bbox` | [`BoundingBox2D`](vision.md#msg-automsgs-msgs-vision-msgs-boundingbox2d) | — | 二维包围框 † |
| 4 | `id` | `string` | — | 目标标识 † |

## `msgs/vision_msgs/detection2d_array.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-detection2darray)=
### Detection2DArray

完整名 `automsgs.msgs.vision_msgs.Detection2DArray`；定义于 `msgs/vision_msgs/detection2d_array.proto:23`。

Array of 2D detections.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与图像坐标系 † |
| 2 | `detections` | [`Detection2D`](vision.md#msg-automsgs-msgs-vision-msgs-detection2d) | repeated | 检测结果列表 † |

## `msgs/vision_msgs/detection3d.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-detection3d)=
### Detection3D

完整名 `automsgs.msgs.vision_msgs.Detection3D`；定义于 `msgs/vision_msgs/detection3d.proto:24`。

3D detection result.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与坐标系 † |
| 2 | `results` | [`ObjectHypothesisWithPose`](vision.md#msg-automsgs-msgs-vision-msgs-objecthypothesiswithpose) | repeated | 类别假设及各自位姿 † |
| 3 | `bbox` | [`BoundingBox3D`](vision.md#msg-automsgs-msgs-vision-msgs-boundingbox3d) | — | 三维包围框 † |
| 4 | `id` | `string` | — | 目标标识 † |

## `msgs/vision_msgs/detection3d_array.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-detection3darray)=
### Detection3DArray

完整名 `automsgs.msgs.vision_msgs.Detection3DArray`；定义于 `msgs/vision_msgs/detection3d_array.proto:23`。

Array of 3D detections.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与坐标系 † |
| 2 | `detections` | [`Detection3D`](vision.md#msg-automsgs-msgs-vision-msgs-detection3d) | repeated | 检测结果列表 † |

## `msgs/vision_msgs/label_info.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-labelinfo)=
### LabelInfo

完整名 `automsgs.msgs.vision_msgs.LabelInfo`；定义于 `msgs/vision_msgs/label_info.proto:23`。

Meta-information about a visual pipeline's label set.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `class_map` | [`VisionClass`](vision.md#msg-automsgs-msgs-vision-msgs-visionclass) | repeated | 类别编号到名称的映射 † |
| 3 | `threshold` | `float` | — | 低于该置信度的结果丢弃 † |

## `msgs/vision_msgs/object_hypothesis.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-objecthypothesis)=
### ObjectHypothesis

完整名 `automsgs.msgs.vision_msgs.ObjectHypothesis`；定义于 `msgs/vision_msgs/object_hypothesis.proto:20`。

Object hypothesis without pose information.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `class_id` | `string` | — | 类别标识 † |
| 2 | `score` | `double` | — | [0,1] |

## `msgs/vision_msgs/object_hypothesis_with_pose.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-objecthypothesiswithpose)=
### ObjectHypothesisWithPose

完整名 `automsgs.msgs.vision_msgs.ObjectHypothesisWithPose`；定义于 `msgs/vision_msgs/object_hypothesis_with_pose.proto:23`。

Object hypothesis with pose information.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `hypothesis` | [`ObjectHypothesis`](vision.md#msg-automsgs-msgs-vision-msgs-objecthypothesis) | — | 类别假设 † |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovariance`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariance) | — | 该假设对应的位姿及协方差 † |

## `msgs/vision_msgs/object_information.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-objectinformation)=
### ObjectInformation

完整名 `automsgs.msgs.vision_msgs.ObjectInformation`；定义于 `msgs/vision_msgs/object_information.proto:23`。

Visualization info for a known object (ROS object_recognition_msgs/ObjectInformation).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 物体名 † |
| 2 | `ground_truth_mesh` | [`automsgs.msgs.shape_msgs.Mesh`](geometry.md#msg-automsgs-msgs-shape-msgs-mesh) | — | 真值网格 † |
| 3 | `ground_truth_point_cloud` | [`automsgs.msgs.sensor_msgs.PointCloud2`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointcloud2) | — | 真值点云 † |

## `msgs/vision_msgs/object_type.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-objecttype)=
### ObjectType

完整名 `automsgs.msgs.vision_msgs.ObjectType`；定义于 `msgs/vision_msgs/object_type.proto:20`。

Known-object type in an object database (ROS object_recognition_msgs/ObjectType).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `key` | `string` | — | Unique identifier in the given database. |
| 2 | `db` | `string` | — | Database parameters as JSON / compressed YAML. |

## `msgs/vision_msgs/point2d.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-point2d)=
### Point2D

完整名 `automsgs.msgs.vision_msgs.Point2D`；定义于 `msgs/vision_msgs/point2d.proto:22`。

Represents a 2D point in pixel coordinates. X is positive right and Y is positive down.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `double` | — | x 像素坐标 † |
| 2 | `y` | `double` | — | y 像素坐标 † |

## `msgs/vision_msgs/pose2d.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-pose2d)=
### Pose2D

完整名 `automsgs.msgs.vision_msgs.Pose2D`；定义于 `msgs/vision_msgs/pose2d.proto:22`。

Represents a 2D pose (position + rotation in radians).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `position` | [`Point2D`](vision.md#msg-automsgs-msgs-vision-msgs-point2d) | — | 平面位置 † |
| 2 | `theta` | `double` | — | 朝向，弧度 † |

## `msgs/vision_msgs/recognized_object.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-recognizedobject)=
### RecognizedObject

完整名 `automsgs.msgs.vision_msgs.RecognizedObject`；定义于 `msgs/vision_msgs/recognized_object.proto:28`。

A recognized object with type, confidence, optional clusters, and pose (ROS object_recognition_msgs/RecognizedObject).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `type` | [`ObjectType`](vision.md#msg-automsgs-msgs-vision-msgs-objecttype) | — | 物体类型枚举 † |
| 3 | `confidence` | `float` | — | 置信度，0 到 1 † |
| 4 | `point_clouds` | [`automsgs.msgs.sensor_msgs.PointCloud2`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointcloud2) | repeated | 物体点云 † |
| 5 | `bounding_mesh` | [`automsgs.msgs.shape_msgs.Mesh`](geometry.md#msg-automsgs-msgs-shape-msgs-mesh) | — | 包围网格 † |
| 6 | `bounding_contours` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | 包围轮廓点 † |
| 7 | `pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovarianceStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariancestamped) | — | 位姿及协方差 † |

## `msgs/vision_msgs/recognized_object_array.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-recognizedobjectarray)=
### RecognizedObjectArray

完整名 `automsgs.msgs.vision_msgs.RecognizedObjectArray`；定义于 `msgs/vision_msgs/recognized_object_array.proto:24`。

A set of recognized objects that can explain a scene (ROS object_recognition_msgs/RecognizedObjectArray).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `objects` | [`RecognizedObject`](vision.md#msg-automsgs-msgs-vision-msgs-recognizedobject) | repeated | 识别结果列表 † |
| 3 | `cooccurrence` | `float` | repeated | 共现矩阵，按行展开 † |

## `msgs/vision_msgs/table.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-table)=
### Table

完整名 `automsgs.msgs.vision_msgs.Table`；定义于 `msgs/vision_msgs/table.proto:24`。

A detected planar table (ROS object_recognition_msgs/Table).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 桌面位姿 † |
| 3 | `convex_hull` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | 桌面凸包顶点 † |

## `msgs/vision_msgs/table_array.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-tablearray)=
### TableArray

完整名 `automsgs.msgs.vision_msgs.TableArray`；定义于 `msgs/vision_msgs/table_array.proto:23`。

Array of detected tables (ROS object_recognition_msgs/TableArray).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `tables` | [`Table`](vision.md#msg-automsgs-msgs-vision-msgs-table) | repeated | 桌面列表 † |

## `msgs/vision_msgs/vision_class.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-visionclass)=
### VisionClass

完整名 `automsgs.msgs.vision_msgs.VisionClass`；定义于 `msgs/vision_msgs/vision_class.proto:20`。

Maps an integer class_id to a human-readable class label.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `class_id` | `uint32` | — | 类别编号 † |
| 2 | `class_name` | `string` | — | 类别名 † |

## `msgs/vision_msgs/vision_info.proto`

包：`automsgs.msgs.vision_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vision-msgs-visioninfo)=
### VisionInfo

完整名 `automsgs.msgs.vision_msgs.VisionInfo`；定义于 `msgs/vision_msgs/vision_info.proto:22`。

Meta-information about a visual pipeline instance.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `method` | `string` | — | 检测方法名 † |
| 3 | `database_location` | `string` | — | 模型库位置 † |
| 4 | `database_version` | `int32` | — | 模型库版本号 † |

## 小结

本页共 28 个消息、2 个枚举（195 个枚举值）、81 个字段；15 个字段在 proto 里有注释，另有 66 个字段的说明来自 notes 登记，合计 81 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
