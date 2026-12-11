# RPC：系统、传感器与语音

覆盖 4 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `rpcs/common.proto`

包：`automsgs.rpcs.common`。1 个消息、0 个枚举。

(msg-automsgs-rpcs-common-status)=
### Status

完整名 `automsgs.rpcs.common.Status`；定义于 `rpcs/common.proto:24`。

Status returned by all RPCs. code: automsgs.msgs.status_msgs.StatusCode (unified table; no CODE_ prefix). Success: OK = 0. Unset/unknown: UNKNOWN = 1.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 状态码枚举 † |
| 2 | `message` | `string` | — | 状态说明 † |

## `rpcs/sensor.proto`

包：`automsgs.rpcs.sensor`。20 个消息、2 个枚举。

(msg-automsgs-rpcs-sensor-parameter)=
### Parameter

完整名 `automsgs.rpcs.sensor.Parameter`；定义于 `rpcs/sensor.proto:77`。

Key-value parameter. Value encoding is implementation-defined (e.g. "true", "30", "0.5"); common keys: enabled, frame_rate_hz, …

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 参数名 † |
| 2 | `value` | `string` | — | 参数值，统一用字符串传输 † |

(msg-automsgs-rpcs-sensor-sensorinfo)=
### SensorInfo

完整名 `automsgs.rpcs.sensor.SensorInfo`；定义于 `rpcs/sensor.proto:82`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sensor_id` | `string` | — | 传感器标识 † |
| 2 | `frame_id` | `string` | — | 数据所在坐标系 † |
| 3 | `type` | [`SensorType`](rpcs_system.md#msg-automsgs-rpcs-sensor-sensortype) | — | 传感器类型枚举 † |
| 4 | `topic` | `string` | — | 数据通道名 † |
| 5 | `parameter_names` | `string` | repeated | Optional discovery hint; empty = client should GetParameters. |

(msg-automsgs-rpcs-sensor-listsensorsrequest)=
### ListSensorsRequest

完整名 `automsgs.rpcs.sensor.ListSensorsRequest`；定义于 `rpcs/sensor.proto:105`。

ListSensors

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |

(msg-automsgs-rpcs-sensor-listsensorsresponse)=
### ListSensorsResponse

完整名 `automsgs.rpcs.sensor.ListSensorsResponse`；定义于 `rpcs/sensor.proto:109`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `sensors` | [`SensorInfo`](rpcs_system.md#msg-automsgs-rpcs-sensor-sensorinfo) | repeated | 传感器列表 † |

(msg-automsgs-rpcs-sensor-getsamplerequest)=
### GetSampleRequest

完整名 `automsgs.rpcs.sensor.GetSampleRequest`；定义于 `rpcs/sensor.proto:118`。

GetSample — latest frame

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sensor_id` | `string` | — | 传感器标识 † |
| 2 | `prefer_compressed` | `bool` | — | When true and sensor is a camera, prefer CompressedImage if available. |

(msg-automsgs-rpcs-sensor-getsampleresponse)=
### GetSampleResponse

完整名 `automsgs.rpcs.sensor.GetSampleResponse`；定义于 `rpcs/sensor.proto:124`。

一次取一帧样本；五个数据字段按 type 只填其中一个。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `sensor_id` | `string` | — | 传感器标识 † |
| 3 | `type` | [`SensorType`](rpcs_system.md#msg-automsgs-rpcs-sensor-sensortype) | — | 传感器类型 † |
| 4 | `image` | [`automsgs.msgs.sensor_msgs.Image`](sensor.md#msg-automsgs-msgs-sensor-msgs-image) | oneof:data | 图像样本 † |
| 5 | `compressed_image` | [`automsgs.msgs.sensor_msgs.CompressedImage`](sensor.md#msg-automsgs-msgs-sensor-msgs-compressedimage) | oneof:data | 压缩图像样本 † |
| 6 | `laser_scan` | [`automsgs.msgs.sensor_msgs.LaserScan`](sensor.md#msg-automsgs-msgs-sensor-msgs-laserscan) | oneof:data | 激光样本 † |
| 7 | `point_cloud` | [`automsgs.msgs.sensor_msgs.PointCloud2`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointcloud2) | oneof:data | 点云样本 † |
| 8 | `imu` | [`automsgs.msgs.sensor_msgs.Imu`](sensor.md#msg-automsgs-msgs-sensor-msgs-imu) | oneof:data | IMU 样本 † |

(msg-automsgs-rpcs-sensor-getparametersrequest)=
### GetParametersRequest

完整名 `automsgs.rpcs.sensor.GetParametersRequest`；定义于 `rpcs/sensor.proto:141`。

Parameters — key-value get / set / persist

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sensor_id` | `string` | — | 传感器标识 † |
| 2 | `names` | `string` | repeated | Empty = return all parameters for the sensor. |

(msg-automsgs-rpcs-sensor-getparametersresponse)=
### GetParametersResponse

完整名 `automsgs.rpcs.sensor.GetParametersResponse`；定义于 `rpcs/sensor.proto:147`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `sensor_id` | `string` | — | 传感器标识 † |
| 3 | `parameters` | [`Parameter`](rpcs_system.md#msg-automsgs-rpcs-sensor-parameter) | repeated | 参数列表 † |

(msg-automsgs-rpcs-sensor-setparametersrequest)=
### SetParametersRequest

完整名 `automsgs.rpcs.sensor.SetParametersRequest`；定义于 `rpcs/sensor.proto:153`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sensor_id` | `string` | — | 传感器标识 † |
| 2 | `parameters` | [`Parameter`](rpcs_system.md#msg-automsgs-rpcs-sensor-parameter) | repeated | 要写入的参数 † |

(msg-automsgs-rpcs-sensor-setparametersresponse)=
### SetParametersResponse

完整名 `automsgs.rpcs.sensor.SetParametersResponse`；定义于 `rpcs/sensor.proto:158`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `parameters` | [`Parameter`](rpcs_system.md#msg-automsgs-rpcs-sensor-parameter) | repeated | Echo of applied (or rejected) values after the attempt. |

(msg-automsgs-rpcs-sensor-saveparametersrequest)=
### SaveParametersRequest

完整名 `automsgs.rpcs.sensor.SaveParametersRequest`；定义于 `rpcs/sensor.proto:164`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sensor_id` | `string` | — | Empty = save configuration for all sensors. |

(msg-automsgs-rpcs-sensor-saveparametersresponse)=
### SaveParametersResponse

完整名 `automsgs.rpcs.sensor.SaveParametersResponse`；定义于 `rpcs/sensor.proto:169`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |

(msg-automsgs-rpcs-sensor-loadparametersrequest)=
### LoadParametersRequest

完整名 `automsgs.rpcs.sensor.LoadParametersRequest`；定义于 `rpcs/sensor.proto:173`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sensor_id` | `string` | — | Empty = load configuration for all sensors. |

(msg-automsgs-rpcs-sensor-loadparametersresponse)=
### LoadParametersResponse

完整名 `automsgs.rpcs.sensor.LoadParametersResponse`；定义于 `rpcs/sensor.proto:178`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |

(msg-automsgs-rpcs-sensor-recordrequest)=
### RecordRequest

完整名 `automsgs.rpcs.sensor.RecordRequest`；定义于 `rpcs/sensor.proto:186`。

Record — capture / export / upload session

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `record_id` | `string` | — | Optional client-defined identifier. |
| 3 | `sensor_ids` | `string` | repeated | Empty = implementation default set (e.g. all enabled sensors). |
| 4 | `uri` | `string` | — | Local path or remote URI where data should be stored / uploaded. |
| 5 | `duration_seconds` | `float` | optional | Optional limits; unset or 0 = implementation default. |
| 6 | `maximum_bytes` | `uint64` | optional | 录制文件上限，字节 † |

(msg-automsgs-rpcs-sensor-recordresponse)=
### RecordResponse

完整名 `automsgs.rpcs.sensor.RecordResponse`；定义于 `rpcs/sensor.proto:200`。

Stream element for Record; also embedded in GetRecordStatus.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`RecordState`](rpcs_system.md#msg-automsgs-rpcs-sensor-recordstate) | — | 录制状态枚举 † |
| 3 | `record_id` | `string` | — | 录制标识 † |
| 4 | `uri` | `string` | — | Effective destination after accept (may equal request.uri). |
| 5 | `bytes_transferred` | `uint64` | optional | Unset = unknown. Bytes written or uploaded so far. |
| 6 | `progress` | `float` | optional | Unset = unknown. Rough progress in [0, 1]. |
| 7 | `active` | `bool` | — | 是否仍在录制 † |
| 8 | `final` | `bool` | — | 是否为终态帧 † |

(msg-automsgs-rpcs-sensor-cancelrecordrequest)=
### CancelRecordRequest

完整名 `automsgs.rpcs.sensor.CancelRecordRequest`；定义于 `rpcs/sensor.proto:214`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `record_id` | `string` | — | Empty = cancel the current active record session. |

(msg-automsgs-rpcs-sensor-cancelrecordresponse)=
### CancelRecordResponse

完整名 `automsgs.rpcs.sensor.CancelRecordResponse`；定义于 `rpcs/sensor.proto:219`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |

(msg-automsgs-rpcs-sensor-getrecordstatusrequest)=
### GetRecordStatusRequest

完整名 `automsgs.rpcs.sensor.GetRecordStatusRequest`；定义于 `rpcs/sensor.proto:223`。

该消息没有字段。

(msg-automsgs-rpcs-sensor-getrecordstatusresponse)=
### GetRecordStatusResponse

完整名 `automsgs.rpcs.sensor.GetRecordStatusResponse`；定义于 `rpcs/sensor.proto:225`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `record` | [`RecordResponse`](rpcs_system.md#msg-automsgs-rpcs-sensor-recordresponse) | — | IDLE: state=IDLE, active=false, final=false. |

(msg-automsgs-rpcs-sensor-sensortype)=
### 枚举 SensorType

完整名 `automsgs.rpcs.sensor.SensorType`；定义于 `rpcs/sensor.proto:66`。

Shared types

| 值 | 数值 |
|---|---|
| `SENSOR_TYPE_UNKNOWN` | 0 |
| `SENSOR_TYPE_CAMERA` | 1 |
| `SENSOR_TYPE_DEPTH_CAMERA` | 2 |
| `SENSOR_TYPE_LASER_SCAN` | 3 |
| `SENSOR_TYPE_POINT_CLOUD` | 4 |
| `SENSOR_TYPE_IMU` | 5 |

(msg-automsgs-rpcs-sensor-recordstate)=
### 枚举 RecordState

完整名 `automsgs.rpcs.sensor.RecordState`；定义于 `rpcs/sensor.proto:91`。

| 值 | 数值 |
|---|---|
| `RECORD_STATE_UNKNOWN` | 0 |
| `RECORD_STATE_IDLE` | 1 |
| `RECORD_STATE_RECORDING` | 2 |
| `RECORD_STATE_UPLOADING` | 3 |
| `RECORD_STATE_SUCCEEDED` | 4 |
| `RECORD_STATE_FAILED` | 5 |
| `RECORD_STATE_CANCELLED` | 6 |

## `rpcs/system.proto`

包：`automsgs.rpcs.system`。38 个消息、4 个枚举。

(msg-automsgs-rpcs-system-heartbeatrequest)=
### HeartbeatRequest

完整名 `automsgs.rpcs.system.HeartbeatRequest`；定义于 `rpcs/system.proto:65`。

Identity / keepalive

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sequence` | `uint64` | — | 心跳序号；响应原样带回，用于配对 † |

(msg-automsgs-rpcs-system-heartbeatresponse)=
### HeartbeatResponse

完整名 `automsgs.rpcs.system.HeartbeatResponse`；定义于 `rpcs/system.proto:69`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `sequence` | `uint64` | — | 原样带回请求序号 † |
| 3 | `robot_time_ns` | `int64` | — | 机器人当前时间，纳秒 † |

(msg-automsgs-rpcs-system-getinforequest)=
### GetInfoRequest

完整名 `automsgs.rpcs.system.GetInfoRequest`；定义于 `rpcs/system.proto:75`。

该消息没有字段。

(msg-automsgs-rpcs-system-getinforesponse)=
### GetInfoResponse

完整名 `automsgs.rpcs.system.GetInfoResponse`；定义于 `rpcs/system.proto:77`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `model` | `string` | — | 机型 † |
| 3 | `serial_number` | `string` | — | 整机序列号 † |
| 4 | `firmware_version` | `string` | — | 固件版本 † |
| 5 | `software_version` | `string` | — | 软件版本 † |
| 6 | `hostname` | `string` | — | 主机名 † |
| 7 | `autonomy_version` | `string` | — | autonomy process / stack version (from autonomy/system runtime). |

(msg-automsgs-rpcs-system-robotidentity)=
### RobotIdentity

完整名 `automsgs.rpcs.system.RobotIdentity`；定义于 `rpcs/system.proto:92`。

Robot full profile (client / cloud Unary; aggregates identity + live state)

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `robot_id` | `string` | — | 机器人标识 † |
| 2 | `model` | `string` | — | 机型 † |
| 3 | `serial_number` | `string` | — | 整机序列号 † |
| 4 | `hostname` | `string` | — | 主机名 † |
| 5 | `firmware_version` | `string` | — | 固件版本 † |
| 6 | `software_version` | `string` | — | 软件版本 † |
| 7 | `autonomy_version` | `string` | — | autonomy 版本 † |
| 8 | `bridge_version` | `string` | — | bridge 版本 † |
| 9 | `fleet_id` | `string` | — | 车队标识 † |
| 10 | `site_id` | `string` | — | 场地标识 † |

(msg-automsgs-rpcs-system-getrobotfullinforequest)=
### GetRobotFullInfoRequest

完整名 `automsgs.rpcs.system.GetRobotFullInfoRequest`；定义于 `rpcs/system.proto:105`。

该消息没有字段。

(msg-automsgs-rpcs-system-robotalert)=
### RobotAlert

完整名 `automsgs.rpcs.system.RobotAlert`；定义于 `rpcs/system.proto:107`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `code` | `string` | — | 告警码 † |
| 2 | `severity` | `string` | — | 严重级别 † |
| 3 | `message` | `string` | — | 告警说明 † |
| 4 | `source` | `string` | — | 告警来源 † |

(msg-automsgs-rpcs-system-robotfullinfo)=
### RobotFullInfo

完整名 `automsgs.rpcs.system.RobotFullInfo`；定义于 `rpcs/system.proto:114`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `identity` | [`RobotIdentity`](rpcs_system.md#msg-automsgs-rpcs-system-robotidentity) | — | 身份信息 † |
| 3 | `state` | [`automsgs.msgs.vehicle_msgs.RobotState`](control.md#msg-automsgs-msgs-vehicle-msgs-robotstate) | — | 载具状态 † |
| 4 | `system_state` | [`SystemState`](rpcs_system.md#msg-automsgs-rpcs-system-systemstate) | — | 系统状态 † |
| 5 | `active_goal` | [`ActiveGoal`](rpcs_system.md#msg-automsgs-rpcs-system-activegoal) | — | 当前任务 † |
| 6 | `health` | [`SystemHealth`](rpcs_system.md#msg-automsgs-rpcs-system-systemhealth) | — | Includes channel lists for alert summarization; use GetHealth for ops dig. |
| 7 | `capabilities` | [`Capabilities`](rpcs_system.md#msg-automsgs-rpcs-system-capabilities) | — | 能力声明 † |
| 8 | `robot_time_ns` | `int64` | — | 机器人当前时间，纳秒 † |
| 9 | `alerts` | [`RobotAlert`](rpcs_system.md#msg-automsgs-rpcs-system-robotalert) | repeated | 未清除的告警 † |

(msg-automsgs-rpcs-system-hostresourcesnapshot)=
### HostResourceSnapshot

完整名 `automsgs.rpcs.system.HostResourceSnapshot`；定义于 `rpcs/system.proto:147`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `cpu_usage_percent` | `float` | optional | From CPU / Mem / HDD / NTP monitors (percent or seconds). |
| 2 | `memory_usage_percent` | `float` | optional | 内存占用百分比 † |
| 3 | `disk_usage_percent` | `float` | optional | 磁盘占用百分比 † |
| 4 | `load_average_1m` | `float` | optional | 1 分钟平均负载 † |
| 5 | `ntp_offset_seconds` | `float` | optional | 与 NTP 的时间偏差，秒 † |

(msg-automsgs-rpcs-system-channelhealth)=
### ChannelHealth

完整名 `automsgs.rpcs.system.ChannelHealth`；定义于 `rpcs/system.proto:157`。

Matches autonomy::system::monitor::ChannelHealth.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `channel` | `string` | — | 通道名 † |
| 2 | `ever_received` | `bool` | — | 启动以来是否收到过数据 † |
| 3 | `healthy` | `bool` | — | 当前是否健康 † |
| 4 | `age_seconds` | `float` | — | 最近一帧距今秒数 † |
| 5 | `rate_hz` | `float` | — | 最近统计的帧率 † |

(msg-automsgs-rpcs-system-latencyhealth)=
### LatencyHealth

完整名 `automsgs.rpcs.system.LatencyHealth`；定义于 `rpcs/system.proto:166`。

Matches autonomy::system::monitor::LatencyHealth.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `channel` | `string` | — | 通道名 † |
| 2 | `ever_received` | `bool` | — | 启动以来是否收到过数据 † |
| 3 | `healthy` | `bool` | — | 当前是否健康 † |
| 4 | `message_age_seconds` | `float` | — | 最近一帧的消息年龄，秒 † |

(msg-automsgs-rpcs-system-processhealth)=
### ProcessHealth

完整名 `automsgs.rpcs.system.ProcessHealth`；定义于 `rpcs/system.proto:174`。

Matches autonomy::system::monitor::ProcessHealth (critical process list).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 进程名 † |
| 2 | `match` | `string` | — | 匹配模式 † |
| 3 | `alive` | `bool` | — | 是否存活 † |
| 4 | `pid` | `int32` | — | 进程号 † |
| 5 | `restart_hint` | `string` | — | 重启建议 † |

(msg-automsgs-rpcs-system-systemhealth)=
### SystemHealth

完整名 `automsgs.rpcs.system.SystemHealth`；定义于 `rpcs/system.proto:183`。

Aggregate health from autonomy/system/monitor registry.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `hazard_level` | [`HazardLevel`](rpcs_system.md#msg-automsgs-rpcs-system-hazardlevel) | — | 总体风险级别 † |
| 2 | `mrm_active` | `bool` | — | MrmHandler publishing zero cmd_vel. |
| 3 | `emergency_stop_latched` | `bool` | — | Software / hardware estop latch (EmergencyStop RPC or external). |
| 4 | `host` | [`HostResourceSnapshot`](rpcs_system.md#msg-automsgs-rpcs-system-hostresourcesnapshot) | — | 主机资源快照 † |
| 5 | `channels` | [`ChannelHealth`](rpcs_system.md#msg-automsgs-rpcs-system-channelhealth) | repeated | 各通道健康 † |
| 6 | `latencies` | [`LatencyHealth`](rpcs_system.md#msg-automsgs-rpcs-system-latencyhealth) | repeated | 各通道延迟健康 † |
| 7 | `detail` | `string` | — | 聚合说明 † |
| 8 | `processes` | [`ProcessHealth`](rpcs_system.md#msg-automsgs-rpcs-system-processhealth) | repeated | 各进程状态 † |

(msg-automsgs-rpcs-system-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.system.GetStatusRequest`；定义于 `rpcs/system.proto:196`。

该消息没有字段。

(msg-automsgs-rpcs-system-getstatusresponse)=
### GetStatusResponse

完整名 `automsgs.rpcs.system.GetStatusResponse`；定义于 `rpcs/system.proto:198`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`SystemState`](rpcs_system.md#msg-automsgs-rpcs-system-systemstate) | — | 系统状态 † |
| 3 | `detail` | `string` | — | 状态说明 † |
| 4 | `battery` | [`automsgs.msgs.sensor_msgs.BatteryState`](sensor.md#msg-automsgs-msgs-sensor-msgs-batterystate) | — | 电池遥测 † |
| 5 | `health` | [`SystemHealth`](rpcs_system.md#msg-automsgs-rpcs-system-systemhealth) | — | Compact health; use GetHealth for full channel/latency lists if heavy. |

(msg-automsgs-rpcs-system-gethealthrequest)=
### GetHealthRequest

完整名 `automsgs.rpcs.system.GetHealthRequest`；定义于 `rpcs/system.proto:207`。

该消息没有字段。

(msg-automsgs-rpcs-system-gethealthresponse)=
### GetHealthResponse

完整名 `automsgs.rpcs.system.GetHealthResponse`；定义于 `rpcs/system.proto:209`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `health` | [`SystemHealth`](rpcs_system.md#msg-automsgs-rpcs-system-systemhealth) | — | 健康快照 † |

(msg-automsgs-rpcs-system-emergencystoprequest)=
### EmergencyStopRequest

完整名 `automsgs.rpcs.system.EmergencyStopRequest`；定义于 `rpcs/system.proto:218`。

Estop

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `reason` | `string` | — | 触发急停的原因 † |

(msg-automsgs-rpcs-system-clearemergencystoprequest)=
### ClearEmergencyStopRequest

完整名 `automsgs.rpcs.system.ClearEmergencyStopRequest`；定义于 `rpcs/system.proto:222`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `reason` | `string` | — | 清除急停的原因 † |
| 2 | `confirmation_token` | `string` | — | 清除急停所需的确认令牌 † |

(msg-automsgs-rpcs-system-cancelallgoalsrequest)=
### CancelAllGoalsRequest

完整名 `automsgs.rpcs.system.CancelAllGoalsRequest`；定义于 `rpcs/system.proto:243`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_kinds` | [`GoalKind`](rpcs_system.md#msg-automsgs-rpcs-system-goalkind) | repeated | Empty = cancel every active domain goal. |
| 2 | `reason` | `string` | — | 批量取消的原因 † |

(msg-automsgs-rpcs-system-getactivegoalrequest)=
### GetActiveGoalRequest

完整名 `automsgs.rpcs.system.GetActiveGoalRequest`；定义于 `rpcs/system.proto:249`。

该消息没有字段。

(msg-automsgs-rpcs-system-activegoal)=
### ActiveGoal

完整名 `automsgs.rpcs.system.ActiveGoal`；定义于 `rpcs/system.proto:251`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `kind` | [`GoalKind`](rpcs_system.md#msg-automsgs-rpcs-system-goalkind) | — | 任务类别枚举 † |
| 3 | `goal_id` | `string` | — | 任务标识 † |
| 4 | `detail` | `string` | — | 任务说明 † |

(msg-automsgs-rpcs-system-getcapabilitiesrequest)=
### GetCapabilitiesRequest

完整名 `automsgs.rpcs.system.GetCapabilitiesRequest`；定义于 `rpcs/system.proto:262`。

Capabilities

该消息没有字段。

(msg-automsgs-rpcs-system-capabilities)=
### Capabilities

完整名 `automsgs.rpcs.system.Capabilities`；定义于 `rpcs/system.proto:264`。

能力声明。字段是 optional bool，不设置等于启用，显式 false 才表示不支持。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `supports_navigation` | `bool` | — | 是否支持导航 † |
| 3 | `supports_follow` | `bool` | — | 是否支持跟随 † |
| 4 | `supports_charge` | `bool` | — | 是否支持回充 † |
| 5 | `supports_mapping` | `bool` | — | 是否支持建图 † |
| 6 | `supports_localization` | `bool` | — | 是否支持定位 † |
| 7 | `supports_teleop` | `bool` | — | 是否支持遥操 † |
| 8 | `supports_sensor_record` | `bool` | — | 是否支持传感器录制 † |
| 9 | `supports_system_monitor` | `bool` | — | 是否支持系统监控 † |
| 10 | `supports_mrm` | `bool` | — | 是否支持最小风险机动 † |
| 11 | `bridge_version` | `string` | — | bridge 版本 † |
| 12 | `autonomy_version` | `string` | — | autonomy 版本 † |
| 13 | `supports_exploration` | `bool` | — | 是否支持探索 † |
| 14 | `supports_ota` | `bool` | — | 是否支持 OTA † |
| 15 | `supports_event_bundle` | `bool` | — | 是否支持事件包导出 † |

(msg-automsgs-rpcs-system-restartmodulerequest)=
### RestartModuleRequest

完整名 `automsgs.rpcs.system.RestartModuleRequest`；定义于 `rpcs/system.proto:286`。

Process control / evidence / OTA / config package

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `module_name` | `string` | — | launch module name, e.g. "planning" |
| 2 | `reason` | `string` | — | 重启原因 † |

(msg-automsgs-rpcs-system-restartmoduleresponse)=
### RestartModuleResponse

完整名 `automsgs.rpcs.system.RestartModuleResponse`；定义于 `rpcs/system.proto:291`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `detail` | `string` | — | 执行结果说明 † |

(msg-automsgs-rpcs-system-getprocessstatusrequest)=
### GetProcessStatusRequest

完整名 `automsgs.rpcs.system.GetProcessStatusRequest`；定义于 `rpcs/system.proto:296`。

该消息没有字段。

(msg-automsgs-rpcs-system-getprocessstatusresponse)=
### GetProcessStatusResponse

完整名 `automsgs.rpcs.system.GetProcessStatusResponse`；定义于 `rpcs/system.proto:298`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `processes` | [`ProcessHealth`](rpcs_system.md#msg-automsgs-rpcs-system-processhealth) | repeated | 各进程状态 † |

(msg-automsgs-rpcs-system-geteventbundlerequest)=
### GetEventBundleRequest

完整名 `automsgs.rpcs.system.GetEventBundleRequest`；定义于 `rpcs/system.proto:303`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `event_id` | `string` | — | Empty = latest event under events/ |

(msg-automsgs-rpcs-system-geteventbundleresponse)=
### GetEventBundleResponse

完整名 `automsgs.rpcs.system.GetEventBundleResponse`；定义于 `rpcs/system.proto:308`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `event_id` | `string` | — | 事件标识 † |
| 3 | `path` | `string` | — | 事件包落盘路径 † |
| 4 | `detail` | `string` | — | 说明 † |

(msg-automsgs-rpcs-system-startotarequest)=
### StartOtaRequest

完整名 `automsgs.rpcs.system.StartOtaRequest`；定义于 `rpcs/system.proto:329`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `package_uri` | `string` | — | Local path or http(s) URI to full/delta package directory or archive. |
| 2 | `package_type` | `string` | — | Optional: "full" \| "delta" \| empty = auto |
| 3 | `prefer_delta` | `bool` | — | 优先使用增量包 † |

(msg-automsgs-rpcs-system-startotaresponse)=
### StartOtaResponse

完整名 `automsgs.rpcs.system.StartOtaResponse`；定义于 `rpcs/system.proto:337`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`OtaState`](rpcs_system.md#msg-automsgs-rpcs-system-otastate) | — | OTA 状态 † |
| 3 | `detail` | `string` | — | 说明 † |

(msg-automsgs-rpcs-system-getotastatusrequest)=
### GetOtaStatusRequest

完整名 `automsgs.rpcs.system.GetOtaStatusRequest`；定义于 `rpcs/system.proto:343`。

该消息没有字段。

(msg-automsgs-rpcs-system-getotastatusresponse)=
### GetOtaStatusResponse

完整名 `automsgs.rpcs.system.GetOtaStatusResponse`；定义于 `rpcs/system.proto:345`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`OtaState`](rpcs_system.md#msg-automsgs-rpcs-system-otastate) | — | OTA 状态 † |
| 3 | `current_version` | `string` | — | 当前版本 † |
| 4 | `target_version` | `string` | — | 目标版本 † |
| 5 | `progress` | `float` | — | 0..1 if known |
| 6 | `detail` | `string` | — | 说明 † |

(msg-automsgs-rpcs-system-abortotarequest)=
### AbortOtaRequest

完整名 `automsgs.rpcs.system.AbortOtaRequest`；定义于 `rpcs/system.proto:354`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `reason` | `string` | — | 中止原因 † |

(msg-automsgs-rpcs-system-abortotaresponse)=
### AbortOtaResponse

完整名 `automsgs.rpcs.system.AbortOtaResponse`；定义于 `rpcs/system.proto:358`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`OtaState`](rpcs_system.md#msg-automsgs-rpcs-system-otastate) | — | OTA 状态 † |

(msg-automsgs-rpcs-system-applyconfigpackagerequest)=
### ApplyConfigPackageRequest

完整名 `automsgs.rpcs.system.ApplyConfigPackageRequest`；定义于 `rpcs/system.proto:363`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `package_uri` | `string` | — | 配置包位置 † |
| 2 | `dry_run` | `bool` | — | 只校验不落盘 † |

(msg-automsgs-rpcs-system-applyconfigpackageresponse)=
### ApplyConfigPackageResponse

完整名 `automsgs.rpcs.system.ApplyConfigPackageResponse`；定义于 `rpcs/system.proto:368`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `detail` | `string` | — | 执行结果说明 † |

(msg-automsgs-rpcs-system-systemstate)=
### 枚举 SystemState

完整名 `automsgs.rpcs.system.SystemState`；定义于 `rpcs/system.proto:131`。

Coarse state + health (monitor-aligned)

| 值 | 数值 |
|---|---|
| `SYSTEM_STATE_UNKNOWN` | 0 |
| `SYSTEM_STATE_IDLE` | 1 |
| `SYSTEM_STATE_BUSY` | 2 |
| `SYSTEM_STATE_ERROR` | 3 |
| `SYSTEM_STATE_ESTOP` | 4 |

(msg-automsgs-rpcs-system-hazardlevel)=
### 枚举 HazardLevel

完整名 `automsgs.rpcs.system.HazardLevel`；定义于 `rpcs/system.proto:140`。

Matches autonomy::system::monitor::HazardLevel (OK/WARN/ERROR).

| 值 | 数值 |
|---|---|
| `HAZARD_LEVEL_UNKNOWN` | 0 |
| `HAZARD_LEVEL_OK` | 1 |
| `HAZARD_LEVEL_WARN` | 2 |
| `HAZARD_LEVEL_ERROR` | 3 |

(msg-automsgs-rpcs-system-goalkind)=
### 枚举 GoalKind

完整名 `automsgs.rpcs.system.GoalKind`；定义于 `rpcs/system.proto:231`。

Goal arbitration

| 值 | 数值 |
|---|---|
| `GOAL_KIND_UNKNOWN` | 0 |
| `GOAL_KIND_NONE` | 1 |
| `GOAL_KIND_NAVIGATION` | 2 |
| `GOAL_KIND_FOLLOW` | 3 |
| `GOAL_KIND_CHARGE` | 4 |
| `GOAL_KIND_MAPPING` | 5 |
| `GOAL_KIND_TELEOP` | 6 |
| `GOAL_KIND_EXPLORATION` | 7 |
| `GOAL_KIND_VOICE` | 8 |

(msg-automsgs-rpcs-system-otastate)=
### 枚举 OtaState

完整名 `automsgs.rpcs.system.OtaState`；定义于 `rpcs/system.proto:315`。

| 值 | 数值 |
|---|---|
| `OTA_STATE_UNKNOWN` | 0 |
| `OTA_STATE_IDLE` | 1 |
| `OTA_STATE_DOWNLOADING` | 2 |
| `OTA_STATE_VERIFYING` | 3 |
| `OTA_STATE_APPLYING` | 4 |
| `OTA_STATE_SWITCHING` | 5 |
| `OTA_STATE_RESTARTING` | 6 |
| `OTA_STATE_HEALTH_GATING` | 7 |
| `OTA_STATE_COMMITTED` | 8 |
| `OTA_STATE_ROLLING_BACK` | 9 |
| `OTA_STATE_FAILED` | 10 |

## `rpcs/voice.proto`

包：`automsgs.rpcs.voice`。4 个消息、2 个枚举。

(msg-automsgs-rpcs-voice-voicecommandrequest)=
### VoiceCommandRequest

完整名 `automsgs.rpcs.voice.VoiceCommandRequest`；定义于 `rpcs/voice.proto:61`。

按 intent 只填对应的一个参数块。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 请求时间 † |
| 2 | `goal_id` | `string` | — | 任务标识 † |
| 3 | `transcript` | `string` | — | Optional ASR transcript (UTF-8). |
| 4 | `intent` | [`VoiceIntent`](rpcs_system.md#msg-automsgs-rpcs-voice-voiceintent) | — | 语音意图枚举 † |
| 5 | `navigate` | [`automsgs.rpcs.navigation.NavigateRequest`](rpcs_navigation.md#msg-automsgs-rpcs-navigation-navigaterequest) | oneof:payload | 导航参数 † |
| 6 | `follow` | [`automsgs.rpcs.follow.FollowRequest`](rpcs_navigation.md#msg-automsgs-rpcs-follow-followrequest) | oneof:payload | 跟随参数 † |
| 7 | `dock` | [`automsgs.rpcs.charge.ReturnRequest`](rpcs_navigation.md#msg-automsgs-rpcs-charge-returnrequest) | oneof:payload | 回充参数 † |
| 8 | `undock` | [`automsgs.rpcs.charge.LeaveRequest`](rpcs_navigation.md#msg-automsgs-rpcs-charge-leaverequest) | oneof:payload | 离桩参数 † |
| 9 | `explore` | [`automsgs.rpcs.exploration.ExploreRequest`](rpcs_navigation.md#msg-automsgs-rpcs-exploration-explorerequest) | oneof:payload | 探索参数 † |

(msg-automsgs-rpcs-voice-voicecommandresponse)=
### VoiceCommandResponse

完整名 `automsgs.rpcs.voice.VoiceCommandResponse`；定义于 `rpcs/voice.proto:76`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | [`automsgs.rpcs.common.Status`](rpcs_system.md#msg-automsgs-rpcs-common-status) | — | 状态码与说明 † |
| 2 | `state` | [`VoiceState`](rpcs_system.md#msg-automsgs-rpcs-voice-voicestate) | — | 语音状态枚举 † |
| 3 | `goal_id` | `string` | — | 任务标识 † |
| 4 | `intent` | [`VoiceIntent`](rpcs_system.md#msg-automsgs-rpcs-voice-voiceintent) | — | 语音意图 † |
| 5 | `detail` | `string` | — | 识别或执行说明 † |
| 6 | `active` | `bool` | — | 是否仍在执行 † |

(msg-automsgs-rpcs-voice-goalrequest)=
### GoalRequest

完整名 `automsgs.rpcs.voice.GoalRequest`；定义于 `rpcs/voice.proto:85`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | `string` | — | 要操作的目标标识；空表示当前目标 † |

(msg-automsgs-rpcs-voice-getstatusrequest)=
### GetStatusRequest

完整名 `automsgs.rpcs.voice.GetStatusRequest`；定义于 `rpcs/voice.proto:89`。

该消息没有字段。

(msg-automsgs-rpcs-voice-voiceintent)=
### 枚举 VoiceIntent

完整名 `automsgs.rpcs.voice.VoiceIntent`；定义于 `rpcs/voice.proto:40`。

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

(msg-automsgs-rpcs-voice-voicestate)=
### 枚举 VoiceState

完整名 `automsgs.rpcs.voice.VoiceState`；定义于 `rpcs/voice.proto:51`。

| 值 | 数值 |
|---|---|
| `VOICE_STATE_UNKNOWN` | 0 |
| `VOICE_STATE_IDLE` | 1 |
| `VOICE_STATE_DISPATCHING` | 2 |
| `VOICE_STATE_RUNNING` | 3 |
| `VOICE_STATE_SUCCEEDED` | 4 |
| `VOICE_STATE_FAILED` | 5 |
| `VOICE_STATE_CANCELLED` | 6 |

## 小结

本页共 63 个消息、8 个枚举（57 个枚举值）、190 个字段；28 个字段在 proto 里有注释，另有 162 个字段的说明来自 notes 登记，合计 190 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
