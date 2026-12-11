# 传感器数据

覆盖 35 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/audio_msgs/audio_data_stamped.proto`

包：`automsgs.msgs.audio_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-audio-msgs-audiodatastamped)=
### AudioDataStamped

完整名 `automsgs.msgs.audio_msgs.AudioDataStamped`；定义于 `msgs/audio_msgs/audio_data_stamped.proto:24`。

Generic interleaved PCM chunk for transport / visualization / recording. Prefer this over Image-as-PCM bags for new publishers.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间 † |
| 2 | `info` | [`AudioInfo`](sensor.md#msg-automsgs-msgs-audio-msgs-audioinfo) | — | 音频格式信息，如采样率与通道数 † |
| 3 | `data` | `bytes` | — | Interleaved PCM bytes matching info.channels / sample_format / sample_rate. |

## `msgs/audio_msgs/audio_info.proto`

包：`automsgs.msgs.audio_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-audio-msgs-audioinfo)=
### AudioInfo

完整名 `automsgs.msgs.audio_msgs.AudioInfo`；定义于 `msgs/audio_msgs/audio_info.proto:21`。

Generic audio stream metadata (ROS audio_common_msgs / Foxglove RawAudio style). Domain-specific mic-array / siren types live under autonomy/audio/proto.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `channels` | `uint32` | — | Number of interleaved channels in the accompanying PCM buffer. |
| 2 | `sample_rate` | `uint32` | — | Sampling rate [Hz]. |
| 3 | `sample_format` | `string` | — | Sample format string (e.g. "S16LE", "F32LE"). |
| 4 | `bitrate` | `uint32` | — | Nominal bitrate [bits/s]; 0 if unknown / uncompressed PCM. |
| 5 | `coding_format` | `string` | — | Coding / container format (e.g. "PCM", "WAVE", "MP3"). |

## `msgs/pcl_msgs/model_coefficients.proto`

包：`automsgs.msgs.pcl_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-pcl-msgs-modelcoefficients)=
### ModelCoefficients

完整名 `automsgs.msgs.pcl_msgs.ModelCoefficients`；定义于 `msgs/pcl_msgs/model_coefficients.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `values` | `float` | repeated | 模型系数 † |

## `msgs/pcl_msgs/point_indices.proto`

包：`automsgs.msgs.pcl_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-pcl-msgs-pointindices)=
### PointIndices

完整名 `automsgs.msgs.pcl_msgs.PointIndices`；定义于 `msgs/pcl_msgs/point_indices.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `indices` | `int32` | repeated | 点索引 † |

## `msgs/pcl_msgs/polygon_mesh.proto`

包：`automsgs.msgs.pcl_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-pcl-msgs-polygonmesh)=
### PolygonMesh

完整名 `automsgs.msgs.pcl_msgs.PolygonMesh`；定义于 `msgs/pcl_msgs/polygon_mesh.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Separate header for the polygonal surface |
| 2 | `cloud` | [`automsgs.msgs.sensor_msgs.PointCloud2`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointcloud2) | — | Vertices of the mesh as a point cloud |
| 3 | `polygons` | [`Vertices`](sensor.md#msg-automsgs-msgs-pcl-msgs-vertices) | repeated | List of polygons |

## `msgs/pcl_msgs/vertices.proto`

包：`automsgs.msgs.pcl_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-pcl-msgs-vertices)=
### Vertices

完整名 `automsgs.msgs.pcl_msgs.Vertices`；定义于 `msgs/pcl_msgs/vertices.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `vertices` | `uint32` | repeated | List of point indices |

## `msgs/sensor_msgs/battery_state.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、3 个枚举。

(msg-automsgs-msgs-sensor-msgs-batterystate)=
### BatteryState

完整名 `automsgs.msgs.sensor_msgs.BatteryState`；定义于 `msgs/sensor_msgs/battery_state.proto:7`。

电池遥测；回充判据用的就是 percentage 与 power_supply_status。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间 † |
| 2 | `voltage` | `float` | — | Volts |
| 3 | `temperature` | `float` | — | Degrees Celsius (NaN if unknown) |
| 4 | `current` | `float` | — | Amps, negative when discharging (NaN if unknown) |
| 5 | `charge` | `float` | — | Ah (NaN if unknown) |
| 6 | `capacity` | `float` | — | Ah, last full capacity (NaN if unknown) |
| 7 | `design_capacity` | `float` | — | Ah, design capacity (NaN if unknown) |
| 8 | `percentage` | `float` | — | 0.0 to 1.0 (NaN if unknown) |
| 9 | `power_supply_status` | [`PowerSupplyStatus`](sensor.md#msg-automsgs-msgs-sensor-msgs-batterystate-powersupplystatus) | — | 充放电状态枚举 † |
| 10 | `power_supply_health` | [`PowerSupplyHealth`](sensor.md#msg-automsgs-msgs-sensor-msgs-batterystate-powersupplyhealth) | — | 健康状态枚举 † |
| 11 | `power_supply_technology` | [`PowerSupplyTechnology`](sensor.md#msg-automsgs-msgs-sensor-msgs-batterystate-powersupplytechnology) | — | 电池化学类型枚举 † |
| 12 | `present` | `bool` | — | 电池是否在位 † |
| 13 | `cell_voltage` | `float` | repeated | 各节电压，伏 † |
| 14 | `cell_temperature` | `float` | repeated | 各节温度，摄氏度 † |
| 15 | `location` | `string` | — | 安装位置描述 † |
| 16 | `serial_number` | `string` | — | 电池序列号 † |

(msg-automsgs-msgs-sensor-msgs-batterystate-powersupplystatus)=
### 枚举 PowerSupplyStatus

完整名 `automsgs.msgs.sensor_msgs.BatteryState.PowerSupplyStatus`；定义于 `msgs/sensor_msgs/battery_state.proto:9`。

Power supply status constants

| 值 | 数值 |
|---|---|
| `POWER_SUPPLY_STATUS_UNKNOWN` | 0 |
| `POWER_SUPPLY_STATUS_CHARGING` | 1 |
| `POWER_SUPPLY_STATUS_DISCHARGING` | 2 |
| `POWER_SUPPLY_STATUS_NOT_CHARGING` | 3 |
| `POWER_SUPPLY_STATUS_FULL` | 4 |

(msg-automsgs-msgs-sensor-msgs-batterystate-powersupplyhealth)=
### 枚举 PowerSupplyHealth

完整名 `automsgs.msgs.sensor_msgs.BatteryState.PowerSupplyHealth`；定义于 `msgs/sensor_msgs/battery_state.proto:18`。

Power supply health constants

| 值 | 数值 |
|---|---|
| `POWER_SUPPLY_HEALTH_UNKNOWN` | 0 |
| `POWER_SUPPLY_HEALTH_GOOD` | 1 |
| `POWER_SUPPLY_HEALTH_OVERHEAT` | 2 |
| `POWER_SUPPLY_HEALTH_DEAD` | 3 |
| `POWER_SUPPLY_HEALTH_OVERVOLTAGE` | 4 |
| `POWER_SUPPLY_HEALTH_UNSPEC_FAILURE` | 5 |
| `POWER_SUPPLY_HEALTH_COLD` | 6 |
| `POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE` | 7 |
| `POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE` | 8 |

(msg-automsgs-msgs-sensor-msgs-batterystate-powersupplytechnology)=
### 枚举 PowerSupplyTechnology

完整名 `automsgs.msgs.sensor_msgs.BatteryState.PowerSupplyTechnology`；定义于 `msgs/sensor_msgs/battery_state.proto:31`。

Power supply technology (chemistry) constants

| 值 | 数值 |
|---|---|
| `POWER_SUPPLY_TECHNOLOGY_UNKNOWN` | 0 |
| `POWER_SUPPLY_TECHNOLOGY_NIMH` | 1 |
| `POWER_SUPPLY_TECHNOLOGY_LION` | 2 |
| `POWER_SUPPLY_TECHNOLOGY_LIPO` | 3 |
| `POWER_SUPPLY_TECHNOLOGY_LIFE` | 4 |
| `POWER_SUPPLY_TECHNOLOGY_NICD` | 5 |
| `POWER_SUPPLY_TECHNOLOGY_LIMN` | 6 |

## `msgs/sensor_msgs/camera_info.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-camerainfo)=
### CameraInfo

完整名 `automsgs.msgs.sensor_msgs.CameraInfo`；定义于 `msgs/sensor_msgs/camera_info.proto:9`。

Camera calibration and acquisition info.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Time of image acquisition, camera coordinate frame ID. |
| 2 | `height` | `uint32` | — | Calibrated image dimensions. |
| 3 | `width` | `uint32` | — | 标定时的图像列数 † |
| 4 | `distortion_model` | `string` | — | Distortion model (e.g. "plumb_bob"). |
| 5 | `d` | `double` | repeated | Distortion parameters. length depends on model |
| 6 | `k` | `double` | repeated | Intrinsic camera matrix K (3x3, row-major, length 9). |
| 7 | `r` | `double` | repeated | Rectification matrix R (3x3, row-major, length 9). |
| 8 | `p` | `double` | repeated | Projection matrix P (3x4, row-major, length 12). |
| 9 | `binning_x` | `uint32` | — | Binning settings. |
| 10 | `binning_y` | `uint32` | — | 垂直像素合并数 † |
| 11 | `roi` | [`RegionOfInterest`](sensor.md#msg-automsgs-msgs-sensor-msgs-regionofinterest) | — | Region of interest. |

## `msgs/sensor_msgs/channel_float32.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-channelfloat32)=
### ChannelFloat32

完整名 `automsgs.msgs.sensor_msgs.ChannelFloat32`；定义于 `msgs/sensor_msgs/channel_float32.proto:6`。

Optional per-point data channel used by PointCloud.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 通道名 † |
| 2 | `values` | `double` | repeated | one value per point |

## `msgs/sensor_msgs/compressed_image.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-compressedimage)=
### CompressedImage

完整名 `automsgs.msgs.sensor_msgs.CompressedImage`；定义于 `msgs/sensor_msgs/compressed_image.proto:8`。

Compressed image (e.g. jpeg/png).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与光学坐标系 † |
| 2 | `format` | `string` | — | Format string, e.g. "jpeg", "png". |
| 3 | `data` | `bytes` | — | Compressed image buffer. |

## `msgs/sensor_msgs/fluid_pressure.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-fluidpressure)=
### FluidPressure

完整名 `automsgs.msgs.sensor_msgs.FluidPressure`；定义于 `msgs/sensor_msgs/fluid_pressure.proto:22`。

Single pressure reading inside a fluid (air, water, etc).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | timestamp of the measurement; frame_id is the sensor location. |
| 2 | `fluid_pressure` | `double` | — | Absolute pressure in Pascals. |
| 3 | `variance` | `double` | — | 0 is interpreted as variance unknown. |

## `msgs/sensor_msgs/illuminance.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-illuminance)=
### Illuminance

完整名 `automsgs.msgs.sensor_msgs.Illuminance`；定义于 `msgs/sensor_msgs/illuminance.proto:24`。

Single photometric illuminance measurement.  Light should be assumed to be measured along the sensor's x-axis (the area of detection is the y-z plane). The illuminance should have a 0 or positive value and be received with the sensor's +X axis pointing toward the light source. Photometric illuminance is the measure of the human eye's sensitivity of the intensity of light encountering or passing through a surface. All other Photometric and Radiometric measurements should not use this message. This message cannot represent: - Luminous intensity (candela/light source output) - Luminance (nits/light output per area) - Irradiance (watt/area), etc. Single photometric illuminance measurement in Lux.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | timestamp is the time the illuminance was measured, frame_id is the location and direction of the reading. |
| 2 | `illuminance` | `double` | — | Measurement of the Photometric Illuminance in Lux. |
| 3 | `variance` | `double` | — | 0 is interpreted as variance unknown. |

## `msgs/sensor_msgs/image.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-image)=
### Image

完整名 `automsgs.msgs.sensor_msgs.Image`；定义于 `msgs/sensor_msgs/image.proto:8`。

Uncompressed image.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与光学坐标系 † |
| 2 | `height` | `uint32` | — | rows |
| 3 | `width` | `uint32` | — | columns |
| 4 | `encoding` | `string` | — | 像素编码，如 rgb8、bgr8、16UC1、32FC1 † |
| 5 | `is_bigendian` | `bool` | — | 多字节像素是否大端 † |
| 6 | `step` | `uint32` | — | bytes per row |
| 7 | `data` | `bytes` | — | raw image data |

## `msgs/sensor_msgs/imu.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-imu)=
### Imu

完整名 `automsgs.msgs.sensor_msgs.Imu`；定义于 `msgs/sensor_msgs/imu.proto:10`。

IMU data.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与 IMU 坐标系 † |
| 2 | `orientation` | [`automsgs.msgs.geometry_msgs.Quaternion`](geometry.md#msg-automsgs-msgs-geometry-msgs-quaternion) | — | 姿态四元数 † |
| 3 | `orientation_covariance` | `double` | repeated | Row-major 3x3 covariance (length 9). |
| 4 | `angular_velocity` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 角速度，弧度每秒 † |
| 5 | `angular_velocity_covariance` | `double` | repeated | 3x3 协方差，行优先 9 个 † |
| 6 | `linear_acceleration` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 线加速度，米每二次方秒 † |
| 7 | `linear_acceleration_covariance` | `double` | repeated | 3x3 协方差，行优先 9 个 † |

## `msgs/sensor_msgs/joint_state.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-jointstate)=
### JointState

完整名 `automsgs.msgs.sensor_msgs.JointState`；定义于 `msgs/sensor_msgs/joint_state.proto:8`。

State of a set of torque-controlled joints.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间 † |
| 2 | `name` | `string` | repeated | 关节名列表 † |
| 3 | `position` | `double` | repeated | 关节位置，弧度或米 † |
| 4 | `velocity` | `double` | repeated | 关节速度 † |
| 5 | `effort` | `double` | repeated | 关节力矩或力 † |

## `msgs/sensor_msgs/joy.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-joy)=
### Joy

完整名 `automsgs.msgs.sensor_msgs.Joy`；定义于 `msgs/sensor_msgs/joy.proto:8`。

Reports the state of a joystick's axes and buttons.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Time at which data is received from the joystick. |
| 2 | `axes` | `float` | repeated | Axes measurements from a joystick. |
| 3 | `buttons` | `int32` | repeated | Button measurements from a joystick. |

## `msgs/sensor_msgs/joy_feedback.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-sensor-msgs-joyfeedback)=
### JoyFeedback

完整名 `automsgs.msgs.sensor_msgs.JoyFeedback`；定义于 `msgs/sensor_msgs/joy_feedback.proto:6`。

Haptic/LED feedback command for a joystick.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `type` | `Type` | — | 反馈类型枚举 † |
| 2 | `id` | `uint32` | — | Id number for each feedback of a given type. |
| 3 | `intensity` | `float` | — | Intensity of the feedback, from 0.0 to 1.0. |

(msg-automsgs-msgs-sensor-msgs-joyfeedback-type)=
### 枚举 Type

完整名 `automsgs.msgs.sensor_msgs.JoyFeedback.Type`；定义于 `msgs/sensor_msgs/joy_feedback.proto:8`。

Type of feedback.

| 值 | 数值 |
|---|---|
| `TYPE_LED` | 0 |
| `TYPE_RUMBLE` | 1 |
| `TYPE_BUZZER` | 2 |

## `msgs/sensor_msgs/joy_feedback_array.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-joyfeedbackarray)=
### JoyFeedbackArray

完整名 `automsgs.msgs.sensor_msgs.JoyFeedbackArray`；定义于 `msgs/sensor_msgs/joy_feedback_array.proto:8`。

Publishes values for multiple feedbacks at once.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `array` | [`JoyFeedback`](sensor.md#msg-automsgs-msgs-sensor-msgs-joyfeedback) | repeated | 反馈列表 † |

## `msgs/sensor_msgs/laser_echo.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-laserecho)=
### LaserEcho

完整名 `automsgs.msgs.sensor_msgs.LaserEcho`；定义于 `msgs/sensor_msgs/laser_echo.proto:6`。

Submessage of MultiEchoLaserScan; not intended for standalone use.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `echoes` | `float` | repeated | Multiple values of ranges or intensities for one angle increment. |

## `msgs/sensor_msgs/laser_scan.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-laserscan)=
### LaserScan

完整名 `automsgs.msgs.sensor_msgs.LaserScan`；定义于 `msgs/sensor_msgs/laser_scan.proto:8`。

Single scan from a planar laser range-finder.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与激光坐标系 † |
| 2 | `angle_min` | `float` | — | 起始角，弧度 † |
| 3 | `angle_max` | `float` | — | 结束角，弧度 † |
| 4 | `angle_increment` | `float` | — | 相邻束的角步长，弧度 † |
| 5 | `time_increment` | `float` | — | 相邻束的时间差，秒 † |
| 6 | `scan_time` | `float` | — | 扫完一帧的时间，秒 † |
| 7 | `range_min` | `float` | — | 有效量程下限，米 † |
| 8 | `range_max` | `float` | — | 有效量程上限，米 † |
| 9 | `ranges` | `float` | repeated | 每束距离，米；无回波用 inf 表示 † |
| 10 | `intensities` | `float` | repeated | 每束强度，可为空 † |

## `msgs/sensor_msgs/magnetic_field.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-magneticfield)=
### MagneticField

完整名 `automsgs.msgs.sensor_msgs.MagneticField`；定义于 `msgs/sensor_msgs/magnetic_field.proto:19`。

Measurement of the Magnetic Field vector at a specific location. If the covariance of the measurement is known, it should be filled in. If all you know is the variance of each measurement, e.g. from the datasheet, just put those along the diagonal. A covariance matrix of all zeros will be interpreted as "covariance unknown", and to use the data a covariance will have to be assumed or gotten from some other source.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | timestamp is the time the field was measured, frame_id is the location and orientation of the field measurement. |
| 2 | `magnetic_field` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | x, y, and z components of the field vector in Tesla. |
| 3 | `magnetic_field_covariance` | `double` | repeated | Row major 3x3 covariance about x, y, z axes (length 9). 0 is interpreted as variance unknown. |

## `msgs/sensor_msgs/multi_dof_joint_state.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-multidofjointstate)=
### MultiDOFJointState

完整名 `automsgs.msgs.sensor_msgs.MultiDOFJointState`；定义于 `msgs/sensor_msgs/multi_dof_joint_state.proto:32`。

Representation of state for joints with multiple degrees of freedom, following the structure of JointState which can only represent a single degree of freedom. It is assumed that a joint in a system corresponds to a transform that gets applied along the kinematic chain. For example, a planar joint (as in URDF) is 3DOF (x, y, yaw) and those 3DOF can be expressed as a transformation matrix, and that transformation matrix can be converted back to (x, y, yaw) Each joint is uniquely identified by its name The header specifies the time at which the joint states were recorded. All the joint states in one message have to be recorded at the same time. This message consists of a multiple arrays, one for each part of the joint state. The goal is to make each of the fields optional. When e.g. your joints have no wrench associated with them, you can leave the wrench array empty. All arrays in this message should have the same size, or be empty. This is the only way to uniquely associate the joint name with the correct states.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `joint_names` | `string` | repeated | 关节名 † |
| 3 | `transforms` | [`automsgs.msgs.geometry_msgs.Transform`](geometry.md#msg-automsgs-msgs-geometry-msgs-transform) | repeated | 各关节变换 † |
| 4 | `twist` | [`automsgs.msgs.geometry_msgs.Twist`](geometry.md#msg-automsgs-msgs-geometry-msgs-twist) | repeated | 各关节速度 † |
| 5 | `wrench` | [`automsgs.msgs.geometry_msgs.Wrench`](geometry.md#msg-automsgs-msgs-geometry-msgs-wrench) | repeated | 各关节力 † |

## `msgs/sensor_msgs/multi_echo_laser_scan.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-multiecholaserscan)=
### MultiEchoLaserScan

完整名 `automsgs.msgs.sensor_msgs.MultiEchoLaserScan`；定义于 `msgs/sensor_msgs/multi_echo_laser_scan.proto:11`。

Single scan from a multi-echo planar laser range-finder.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与激光坐标系 † |
| 2 | `angle_min` | `float` | — | 起始角，弧度 † |
| 3 | `angle_max` | `float` | — | 结束角，弧度 † |
| 4 | `angle_increment` | `float` | — | 相邻束的角步长，弧度 † |
| 5 | `time_increment` | `float` | — | 相邻束的时间差，秒 † |
| 6 | `scan_time` | `float` | — | 扫完一帧的时间，秒 † |
| 7 | `range_min` | `float` | — | 有效量程下限，米 † |
| 8 | `range_max` | `float` | — | 有效量程上限，米 † |
| 9 | `ranges` | [`LaserEcho`](sensor.md#msg-automsgs-msgs-sensor-msgs-laserecho) | repeated | 每束的多回波距离列表 † |
| 10 | `intensities` | [`LaserEcho`](sensor.md#msg-automsgs-msgs-sensor-msgs-laserecho) | repeated | 每束的多回波强度列表 † |

## `msgs/sensor_msgs/nav_sat_fix.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-sensor-msgs-navsatfix)=
### NavSatFix

完整名 `automsgs.msgs.sensor_msgs.NavSatFix`；定义于 `msgs/sensor_msgs/nav_sat_fix.proto:10`。

Navigation Satellite fix for any Global Navigation Satellite System. Specified using the WGS 84 reference ellipsoid.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `status` | [`NavSatStatus`](sensor.md#msg-automsgs-msgs-sensor-msgs-navsatstatus) | — | Satellite fix status information. |
| 3 | `latitude` | `double` | — | Latitude [degrees]. Positive is north of equator; negative is south. |
| 4 | `longitude` | `double` | — | Longitude [degrees]. Positive is east of prime meridian; negative is west. |
| 5 | `altitude` | `double` | — | Altitude [m] above the WGS 84 ellipsoid (NaN if not available). |
| 6 | `position_covariance` | `double` | repeated | Position covariance [m^2] in ENU, row-major 3x3, length 9. |
| 7 | `position_covariance_type` | [`CovarianceType`](sensor.md#msg-automsgs-msgs-sensor-msgs-navsatfix-covariancetype) | — | 协方差类型枚举 † |

(msg-automsgs-msgs-sensor-msgs-navsatfix-covariancetype)=
### 枚举 CovarianceType

完整名 `automsgs.msgs.sensor_msgs.NavSatFix.CovarianceType`；定义于 `msgs/sensor_msgs/nav_sat_fix.proto:29`。

Covariance type.

| 值 | 数值 |
|---|---|
| `COVARIANCE_TYPE_UNKNOWN` | 0 |
| `COVARIANCE_TYPE_APPROXIMATED` | 1 |
| `COVARIANCE_TYPE_DIAGONAL_KNOWN` | 2 |
| `COVARIANCE_TYPE_KNOWN` | 3 |

## `msgs/sensor_msgs/nav_sat_status.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、2 个枚举。

(msg-automsgs-msgs-sensor-msgs-navsatstatus)=
### NavSatStatus

完整名 `automsgs.msgs.sensor_msgs.NavSatStatus`；定义于 `msgs/sensor_msgs/nav_sat_status.proto:6`。

Navigation Satellite fix status for any Global Navigation Satellite System.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status` | `Status` | — | 定位状态枚举 † |
| 2 | `service` | `uint32` | — | 定位服务类型枚举 † |

(msg-automsgs-msgs-sensor-msgs-navsatstatus-status)=
### 枚举 Status

完整名 `automsgs.msgs.sensor_msgs.NavSatStatus.Status`；定义于 `msgs/sensor_msgs/nav_sat_status.proto:8`。

Fix status.

| 值 | 数值 | 说明 |
|---|---|---|
| `STATUS_NO_FIX` | 0 | unable to fix position |
| `STATUS_FIX` | 1 | unaugmented fix |
| `STATUS_SBAS_FIX` | 2 | with satellite-based augmentation |
| `STATUS_GBAS_FIX` | 3 | with ground-based augmentation |

(msg-automsgs-msgs-sensor-msgs-navsatstatus-service)=
### 枚举 Service

完整名 `automsgs.msgs.sensor_msgs.NavSatStatus.Service`；定义于 `msgs/sensor_msgs/nav_sat_status.proto:18`。

Bitmask of GNSS services used by the receiver.

| 值 | 数值 | 说明 |
|---|---|---|
| `SERVICE_UNKNOWN` | 0 | — |
| `SERVICE_GPS` | 1 | — |
| `SERVICE_GLONASS` | 2 | — |
| `SERVICE_COMPASS` | 4 | includes BeiDou |
| `SERVICE_GALILEO` | 8 | — |

## `msgs/sensor_msgs/point_cloud.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-pointcloud)=
### PointCloud

完整名 `automsgs.msgs.sensor_msgs.PointCloud`；定义于 `msgs/sensor_msgs/point_cloud.proto:11`。

Deprecated in favor of PointCloud2. Holds a collection of 3D points plus optional per-point channels.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Time of sensor data acquisition, coordinate frame ID. |
| 2 | `points` | [`automsgs.msgs.geometry_msgs.Point32`](geometry.md#msg-automsgs-msgs-geometry-msgs-point32) | repeated | 3D points in the frame given by the header. |
| 3 | `channels` | [`ChannelFloat32`](sensor.md#msg-automsgs-msgs-sensor-msgs-channelfloat32) | repeated | Optional channels associated 1:1 with points. |

## `msgs/sensor_msgs/point_cloud2.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-pointcloud2)=
### PointCloud2

完整名 `automsgs.msgs.sensor_msgs.PointCloud2`；定义于 `msgs/sensor_msgs/point_cloud2.proto:9`。

3D point cloud data.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与坐标系 † |
| 2 | `height` | `uint32` | — | 行数，无序点云为 1 † |
| 3 | `width` | `uint32` | — | 每行点数 † |
| 4 | `fields` | [`PointField`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointfield) | repeated | 字段描述列表 † |
| 5 | `is_bigendian` | `bool` | — | 字段字节序是否大端 † |
| 6 | `point_step` | `uint32` | — | 单个点占用的字节数 † |
| 7 | `row_step` | `uint32` | — | 单行占用的字节数 † |
| 8 | `data` | `bytes` | — | 原始点数据，按 fields 解释 † |
| 9 | `is_dense` | `bool` | — | 是否保证没有 NaN/Inf 点 † |

## `msgs/sensor_msgs/point_field.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-sensor-msgs-pointfield)=
### PointField

完整名 `automsgs.msgs.sensor_msgs.PointField`；定义于 `msgs/sensor_msgs/point_field.proto:6`。

Description of one field within a PointCloud2 point.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 字段名，如 x、y、z、intensity † |
| 2 | `offset` | `uint32` | — | 字段在单个点内的字节偏移 † |
| 3 | `datatype` | [`DataType`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointfield-datatype) | — | 元素类型枚举 † |
| 4 | `count` | `uint32` | — | 该字段的元素个数 † |

(msg-automsgs-msgs-sensor-msgs-pointfield-datatype)=
### 枚举 DataType

完整名 `automsgs.msgs.sensor_msgs.PointField.DataType`；定义于 `msgs/sensor_msgs/point_field.proto:7`。

| 值 | 数值 |
|---|---|
| `DATA_TYPE_UNKNOWN` | 0 |
| `INT8` | 1 |
| `UINT8` | 2 |
| `INT16` | 3 |
| `UINT16` | 4 |
| `INT32` | 5 |
| `UINT32` | 6 |
| `FLOAT32` | 7 |
| `FLOAT64` | 8 |

## `msgs/sensor_msgs/radar.proto`

包：`automsgs.msgs.sensor_msgs`。4 个消息、1 个枚举。

(msg-automsgs-msgs-sensor-msgs-radartrack)=
### RadarTrack

完整名 `automsgs.msgs.sensor_msgs.RadarTrack`；定义于 `msgs/sensor_msgs/radar.proto:26`。

FMCW radar track relative to the radar frame. Not intended alone; use RadarTracks for stamped arrays.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `uuid` | [`automsgs.msgs.unique_identifier_msgs.UUID`](basic.md#msg-automsgs-msgs-unique-identifier-msgs-uuid) | — | Unique object id from the radar. |
| 2 | `position` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | Centroid; z ignored for 2D tracking. |
| 3 | `velocity` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 目标速度 † |
| 4 | `acceleration` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 目标加速度 † |
| 5 | `size` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | Size in the sensor frame (e.g. length/width/height). |
| 6 | `classification` | `uint32` | — | Optional class; prefer Classification values, vendors may use >= 32000. |
| 7 | `position_covariance` | `float` | repeated | Upper-triangle covariances about x, y, z (length 6 each). |
| 8 | `velocity_covariance` | `float` | repeated | 速度协方差 † |
| 9 | `acceleration_covariance` | `float` | repeated | 加速度协方差 † |
| 10 | `size_covariance` | `float` | repeated | 尺寸协方差 † |

(msg-automsgs-msgs-sensor-msgs-radartrack-classification)=
### 枚举 Classification

完整名 `automsgs.msgs.sensor_msgs.RadarTrack.Classification`；定义于 `msgs/sensor_msgs/radar.proto:28`。

Object classifications. Vendor-specific values may start at 32000 (e.g. Car).

| 值 | 数值 |
|---|---|
| `NO_CLASSIFICATION` | 0 |
| `STATIC` | 1 |
| `DYNAMIC` | 2 |

(msg-automsgs-msgs-sensor-msgs-radartracks)=
### RadarTracks

完整名 `automsgs.msgs.sensor_msgs.RadarTracks`；定义于 `msgs/sensor_msgs/radar.proto:54`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `tracks` | [`RadarTrack`](sensor.md#msg-automsgs-msgs-sensor-msgs-radartrack) | repeated | 目标列表 † |

(msg-automsgs-msgs-sensor-msgs-radarreturn)=
### RadarReturn

完整名 `automsgs.msgs.sensor_msgs.RadarReturn`；定义于 `msgs/sensor_msgs/radar.proto:61`。

Single detection relative to the radar frame. Not intended alone; use RadarScan for stamped arrays.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `range` | `float` | — | Distance (m) from the sensor to the detected return. |
| 2 | `azimuth` | `float` | — | Azimuth (rad); positive anticlockwise per REP-0103. |
| 3 | `elevation` | `float` | — | Elevation (rad); negative below sensor; 0 for 2D radar. |
| 4 | `doppler_velocity` | `float` | — | Doppler speed (m/s). |
| 5 | `amplitude` | `float` | — | Amplitude (dB). |

(msg-automsgs-msgs-sensor-msgs-radarscan)=
### RadarScan

完整名 `automsgs.msgs.sensor_msgs.RadarScan`；定义于 `msgs/sensor_msgs/radar.proto:74`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `returns` | [`RadarReturn`](sensor.md#msg-automsgs-msgs-sensor-msgs-radarreturn) | repeated | 回波列表 † |

## `msgs/sensor_msgs/range.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-sensor-msgs-range)=
### Range

完整名 `automsgs.msgs.sensor_msgs.Range`；定义于 `msgs/sensor_msgs/range.proto:9`。

Single range reading from an active ranger.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 采集时间与坐标系 † |
| 2 | `radiation_type` | [`RadiationType`](sensor.md#msg-automsgs-msgs-sensor-msgs-range-radiationtype) | — | 测距介质枚举，超声或红外 † |
| 3 | `field_of_view` | `float` | — | Size of the arc the distance reading is valid for [rad]. |
| 4 | `min_range` | `float` | — | Minimum and maximum range values [m]. |
| 5 | `max_range` | `float` | — | 量程上限，米 † |
| 6 | `range` | `float` | — | Range data [m]. |

(msg-automsgs-msgs-sensor-msgs-range-radiationtype)=
### 枚举 RadiationType

完整名 `automsgs.msgs.sensor_msgs.Range.RadiationType`；定义于 `msgs/sensor_msgs/range.proto:13`。

Radiation type.

| 值 | 数值 |
|---|---|
| `ULTRASOUND` | 0 |
| `INFRARED` | 1 |

## `msgs/sensor_msgs/region_of_interest.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-regionofinterest)=
### RegionOfInterest

完整名 `automsgs.msgs.sensor_msgs.RegionOfInterest`；定义于 `msgs/sensor_msgs/region_of_interest.proto:6`。

Region of interest within an image.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x_offset` | `uint32` | — | Leftmost pixel of the ROI |
| 2 | `y_offset` | `uint32` | — | Topmost pixel of the ROI |
| 3 | `height` | `uint32` | — | Height of ROI |
| 4 | `width` | `uint32` | — | Width of ROI |
| 5 | `do_rectify` | `bool` | — | True if a distinct rectified ROI should be calculated from the raw ROI. |

## `msgs/sensor_msgs/relative_humidity.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-relativehumidity)=
### RelativeHumidity

完整名 `automsgs.msgs.sensor_msgs.RelativeHumidity`；定义于 `msgs/sensor_msgs/relative_humidity.proto:12`。

Single reading from a relative humidity sensor.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | timestamp of the measurement; frame_id is the sensor location. |
| 2 | `relative_humidity` | `double` | — | Relative humidity from 0.0 (no water vapor) to 1.0 (saturation). |
| 3 | `variance` | `double` | — | 0 is interpreted as variance unknown. |

## `msgs/sensor_msgs/temperature.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-temperature)=
### Temperature

完整名 `automsgs.msgs.sensor_msgs.Temperature`；定义于 `msgs/sensor_msgs/temperature.proto:10`。

Single temperature reading.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `temperature` | `double` | — | 温度，摄氏度 † |
| 3 | `variance` | `double` | — | 测量方差 † |

## `msgs/sensor_msgs/time_reference.proto`

包：`automsgs.msgs.sensor_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-sensor-msgs-timereference)=
### TimeReference

完整名 `automsgs.msgs.sensor_msgs.TimeReference`；定义于 `msgs/sensor_msgs/time_reference.proto:9`。

Measurement from an external time source not synchronized with the system clock.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `time_ref` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 外部参考时间 † |
| 3 | `source` | `string` | — | 时间源说明 † |

## `msgs/stereo_msgs/disparity_image.proto`

包：`automsgs.msgs.stereo_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-stereo-msgs-disparityimage)=
### DisparityImage

完整名 `automsgs.msgs.stereo_msgs.DisparityImage`；定义于 `msgs/stereo_msgs/disparity_image.proto:24`。

Floating point disparity image with stereo geometry.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Separate header for compatibility with TimeSynchronizer. |
| 2 | `image` | [`automsgs.msgs.sensor_msgs.Image`](sensor.md#msg-automsgs-msgs-sensor-msgs-image) | — | Disparity image, adjusted for principal point offsets. |
| 3 | `f` | `float` | — | Stereo geometry: depth Z = f * T / d. focal length in pixels |
| 4 | `t` | `float` | — | baseline in world units |
| 5 | `valid_window` | [`automsgs.msgs.sensor_msgs.RegionOfInterest`](sensor.md#msg-automsgs-msgs-sensor-msgs-regionofinterest) | — | Subwindow of potentially valid disparity values. |
| 6 | `min_disparity` | `float` | — | Range of disparities searched. |
| 7 | `max_disparity` | `float` | — | 最大视差，像素 † |
| 8 | `delta_d` | `float` | — | Smallest allowed disparity increment. |

## 小结

本页共 38 个消息、10 个枚举（51 个枚举值）、181 个字段；85 个字段在 proto 里有注释，另有 96 个字段的说明来自 notes 登记，合计 181 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
