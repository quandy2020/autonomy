# 几何、变换与轨迹

覆盖 43 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/geometry_msgs/accel.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-accel)=
### Accel

完整名 `automsgs.msgs.geometry_msgs.Accel`；定义于 `msgs/geometry_msgs/accel.proto:22`。

This expresses acceleration in free space broken into its linear and angular parts.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `linear` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 线加速度，米每二次方秒 † |
| 2 | `angular` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 角加速度，弧度每二次方秒 † |

## `msgs/geometry_msgs/accel_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-accelstamped)=
### AccelStamped

完整名 `automsgs.msgs.geometry_msgs.AccelStamped`；定义于 `msgs/geometry_msgs/accel_stamped.proto:23`。

An accel with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `accel` | {ref}`Accel <msg-automsgs-msgs-geometry-msgs-accel>` | — | 加速度 † |

## `msgs/geometry_msgs/accel_with_covariance.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-accelwithcovariance)=
### AccelWithCovariance

完整名 `automsgs.msgs.geometry_msgs.AccelWithCovariance`；定义于 `msgs/geometry_msgs/accel_with_covariance.proto:22`。

This expresses acceleration in free space with uncertainty.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `accel` | {ref}`Accel <msg-automsgs-msgs-geometry-msgs-accel>` | — | 加速度 † |
| 2 | `covariance` | `double` | repeated | Row-major representation of the 6x6 covariance matrix. In order: (x, y, z, rot about X, rot about Y, rot about Z). |

## `msgs/geometry_msgs/accel_with_covariance_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-accelwithcovariancestamped)=
### AccelWithCovarianceStamped

完整名 `automsgs.msgs.geometry_msgs.AccelWithCovarianceStamped`；定义于 `msgs/geometry_msgs/accel_with_covariance_stamped.proto:23`。

This represents an estimated accel with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `accel` | {ref}`AccelWithCovariance <msg-automsgs-msgs-geometry-msgs-accelwithcovariance>` | — | 加速度及协方差 † |

## `msgs/geometry_msgs/inertia.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-inertia)=
### Inertia

完整名 `automsgs.msgs.geometry_msgs.Inertia`；定义于 `msgs/geometry_msgs/inertia.proto:22`。

Rigid body inertia properties.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `m` | `double` | — | Mass [kg] |
| 2 | `com` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | Center of mass [m] |
| 3 | `ixx` | `double` | — | Inertia tensor components [kg m^2]. |
| 4 | `ixy` | `double` | — | 惯性张量 xy 分量 † |
| 5 | `ixz` | `double` | — | 惯性张量 xz 分量 † |
| 6 | `iyy` | `double` | — | 惯性张量 yy 分量 † |
| 7 | `iyz` | `double` | — | 惯性张量 yz 分量 † |
| 8 | `izz` | `double` | — | 惯性张量 zz 分量 † |

## `msgs/geometry_msgs/inertia_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-inertiastamped)=
### InertiaStamped

完整名 `automsgs.msgs.geometry_msgs.InertiaStamped`；定义于 `msgs/geometry_msgs/inertia_stamped.proto:23`。

An Inertia with a time stamp and reference frame.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `inertia` | {ref}`Inertia <msg-automsgs-msgs-geometry-msgs-inertia>` | — | 惯性参数 † |

## `msgs/geometry_msgs/point.proto`

包：`automsgs.msgs.geometry_msgs`。5 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-point)=
### Point

完整名 `automsgs.msgs.geometry_msgs.Point`；定义于 `msgs/geometry_msgs/point.proto:22`。

This contains the position of a point in free space.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `double` | — | x 坐标，单位由使用方约定；本仓库几何消息按米 † |
| 2 | `y` | `double` | — | y 坐标 † |
| 3 | `z` | `double` | — | z 坐标 † |

(msg-automsgs-msgs-geometry-msgs-pointenu)=
### PointENU

完整名 `automsgs.msgs.geometry_msgs.PointENU`；定义于 `msgs/geometry_msgs/point.proto:28`。

ENU 局部坐标点。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `double` | — | 东向坐标，米 † |
| 2 | `y` | `double` | — | 北向坐标，米 † |
| 3 | `z` | `double` | — | 天向坐标，米 † |

(msg-automsgs-msgs-geometry-msgs-pointllh)=
### PointLLH

完整名 `automsgs.msgs.geometry_msgs.PointLLH`；定义于 `msgs/geometry_msgs/point.proto:34`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `lon` | `double` | — | 经度，度 † |
| 2 | `lat` | `double` | — | 纬度，度 † |
| 3 | `height` | `double` | — | 高程，米 † |

(msg-automsgs-msgs-geometry-msgs-point2d)=
### Point2D

完整名 `automsgs.msgs.geometry_msgs.Point2D`；定义于 `msgs/geometry_msgs/point.proto:40`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `float` | — | x 坐标，单精度 † |
| 2 | `y` | `float` | — | y 坐标，单精度 † |

(msg-automsgs-msgs-geometry-msgs-pointxyzit)=
### PointXYZIT

完整名 `automsgs.msgs.geometry_msgs.PointXYZIT`；定义于 `msgs/geometry_msgs/point.proto:45`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `float` | — | x 坐标，米 † |
| 2 | `y` | `float` | — | y 坐标，米 † |
| 3 | `z` | `float` | — | z 坐标，米 † |
| 4 | `intensity` | `uint32` | — | 反射强度 † |
| 5 | `timestamp` | {ref}`automsgs.msgs.builtin_interfaces.Time <msg-automsgs-msgs-builtin-interfaces-time>` | — | 该点的采集时间 † |

## `msgs/geometry_msgs/point32.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-point32)=
### Point32

完整名 `automsgs.msgs.geometry_msgs.Point32`；定义于 `msgs/geometry_msgs/point32.proto:21`。

This contains the position of a point in free space(with 32 bits of precision). It is recommended to use Point wherever possible instead of Point32.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `float` | — | x 坐标，单精度 † |
| 2 | `y` | `float` | — | y 坐标 † |
| 3 | `z` | `float` | — | z 坐标 † |

## `msgs/geometry_msgs/point_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-pointstamped)=
### PointStamped

完整名 `automsgs.msgs.geometry_msgs.PointStamped`；定义于 `msgs/geometry_msgs/point_stamped.proto:23`。

This represents a Point with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `point` | {ref}`Point <msg-automsgs-msgs-geometry-msgs-point>` | — | 三维点 † |

## `msgs/geometry_msgs/polygon.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-polygon)=
### Polygon

完整名 `automsgs.msgs.geometry_msgs.Polygon`；定义于 `msgs/geometry_msgs/polygon.proto:22`。

A specification of a polygon where the first and last points are assumed to be connected.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `points` | {ref}`Point32 <msg-automsgs-msgs-geometry-msgs-point32>` | repeated | 顶点列表，首尾不重复 † |

## `msgs/geometry_msgs/polygon_instance.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-polygoninstance)=
### PolygonInstance

完整名 `automsgs.msgs.geometry_msgs.PolygonInstance`；定义于 `msgs/geometry_msgs/polygon_instance.proto:22`。

A polygon with a unique id for disambiguating multiple instances.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `polygon` | {ref}`Polygon <msg-automsgs-msgs-geometry-msgs-polygon>` | — | 多边形顶点 † |
| 2 | `id` | `int64` | — | 实例标识 † |

## `msgs/geometry_msgs/polygon_instance_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-polygoninstancestamped)=
### PolygonInstanceStamped

完整名 `automsgs.msgs.geometry_msgs.PolygonInstanceStamped`；定义于 `msgs/geometry_msgs/polygon_instance_stamped.proto:23`。

Timestamped PolygonInstance in a reference frame.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `polygon` | {ref}`PolygonInstance <msg-automsgs-msgs-geometry-msgs-polygoninstance>` | — | 带实例标识的多边形 † |

## `msgs/geometry_msgs/polygon_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-polygonstamped)=
### PolygonStamped

完整名 `automsgs.msgs.geometry_msgs.PolygonStamped`；定义于 `msgs/geometry_msgs/polygon_stamped.proto:23`。

This represents a Polygon with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `polygon` | {ref}`Polygon <msg-automsgs-msgs-geometry-msgs-polygon>` | — | 多边形 † |

## `msgs/geometry_msgs/pose.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-pose)=
### Pose

完整名 `automsgs.msgs.geometry_msgs.Pose`；定义于 `msgs/geometry_msgs/pose.proto:23`。

A representation of pose in free space, composed of position and orientation.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `position` | {ref}`Point <msg-automsgs-msgs-geometry-msgs-point>` | — | 位置 † |
| 2 | `orientation` | {ref}`Quaternion <msg-automsgs-msgs-geometry-msgs-quaternion>` | — | 朝向 † |

## `msgs/geometry_msgs/pose2d.proto`

包：`automsgs.msgs.geometry_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-pose2d)=
### Pose2D

完整名 `automsgs.msgs.geometry_msgs.Pose2D`；定义于 `msgs/geometry_msgs/pose2d.proto:22`。

Deprecated 2D pose (x, y, theta).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `double` | — | x 坐标，米 † |
| 2 | `y` | `double` | — | y 坐标，米 † |
| 3 | `theta` | `double` | — | 航向角，弧度 † |

(msg-automsgs-msgs-geometry-msgs-pose2dstamped)=
### Pose2DStamped

完整名 `automsgs.msgs.geometry_msgs.Pose2DStamped`；定义于 `msgs/geometry_msgs/pose2d.proto:28`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `pose` | {ref}`Pose2D <msg-automsgs-msgs-geometry-msgs-pose2d>` | — | 平面位姿 † |

## `msgs/geometry_msgs/pose_array.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-posearray)=
### PoseArray

完整名 `automsgs.msgs.geometry_msgs.PoseArray`；定义于 `msgs/geometry_msgs/pose_array.proto:23`。

An array of poses with a header for global reference.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `poses` | {ref}`Pose <msg-automsgs-msgs-geometry-msgs-pose>` | repeated | 位姿列表 † |

## `msgs/geometry_msgs/pose_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-posestamped)=
### PoseStamped

完整名 `automsgs.msgs.geometry_msgs.PoseStamped`；定义于 `msgs/geometry_msgs/pose_stamped.proto:23`。

A Pose with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `pose` | {ref}`Pose <msg-automsgs-msgs-geometry-msgs-pose>` | — | 位姿 † |

(msg-automsgs-msgs-geometry-msgs-posestampedarray)=
### PoseStampedArray

完整名 `automsgs.msgs.geometry_msgs.PoseStampedArray`；定义于 `msgs/geometry_msgs/pose_stamped.proto:28`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `poses` | {ref}`Pose <msg-automsgs-msgs-geometry-msgs-pose>` | repeated | 位姿列表；每条不再单独带 header † |

## `msgs/geometry_msgs/pose_with_covariance.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-posewithcovariance)=
### PoseWithCovariance

完整名 `automsgs.msgs.geometry_msgs.PoseWithCovariance`；定义于 `msgs/geometry_msgs/pose_with_covariance.proto:22`。

Pose in free space with covariance.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | {ref}`PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 位姿；本仓库此字段类型是 PoseStamped，比 ROS 的 Pose 多一层 header † |
| 2 | `covariance` | `double` | repeated | Row-major 6x6 covariance matrix (length 36): (x, y, z, rot_X, rot_Y, rot_Z). |

## `msgs/geometry_msgs/pose_with_covariance_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-posewithcovariancestamped)=
### PoseWithCovarianceStamped

完整名 `automsgs.msgs.geometry_msgs.PoseWithCovarianceStamped`；定义于 `msgs/geometry_msgs/pose_with_covariance_stamped.proto:23`。

Estimated pose with reference frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `pose` | {ref}`PoseWithCovariance <msg-automsgs-msgs-geometry-msgs-posewithcovariance>` | — | 位姿及其 6x6 协方差 † |

## `msgs/geometry_msgs/quaternion.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-quaternion)=
### Quaternion

完整名 `automsgs.msgs.geometry_msgs.Quaternion`；定义于 `msgs/geometry_msgs/quaternion.proto:20`。

This represents an orientation in free space in quaternion form.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `double` | — | 旋转轴 x 分量 † |
| 2 | `y` | `double` | — | 旋转轴 y 分量 † |
| 3 | `z` | `double` | — | 旋转轴 z 分量 † |
| 4 | `w` | `double` | — | 实部 † |

## `msgs/geometry_msgs/quaternion_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-quaternionstamped)=
### QuaternionStamped

完整名 `automsgs.msgs.geometry_msgs.QuaternionStamped`；定义于 `msgs/geometry_msgs/quaternion_stamped.proto:23`。

This represents an orientation with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `quaternion` | {ref}`Quaternion <msg-automsgs-msgs-geometry-msgs-quaternion>` | — | 四元数 † |

## `msgs/geometry_msgs/transform.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-transform)=
### Transform

完整名 `automsgs.msgs.geometry_msgs.Transform`；定义于 `msgs/geometry_msgs/transform.proto:25`。

This represents the transform between two coordinate frames in free space.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `translation` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 平移，米 † |
| 2 | `rotation` | {ref}`Quaternion <msg-automsgs-msgs-geometry-msgs-quaternion>` | — | 旋转四元数 † |

## `msgs/geometry_msgs/transform_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-transformstamped)=
### TransformStamped

完整名 `automsgs.msgs.geometry_msgs.TransformStamped`；定义于 `msgs/geometry_msgs/transform_stamped.proto:25`。

This expresses a transform from coordinate frame header.frame_id to the coordinate frame child_frame_id at the time of header.stamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 父坐标系与时间戳 † |
| 2 | `child_frame_id` | `string` | — | 子坐标系名 † |
| 3 | `transform` | {ref}`Transform <msg-automsgs-msgs-geometry-msgs-transform>` | — | 父坐标系到子坐标系的变换 † |

(msg-automsgs-msgs-geometry-msgs-transformstampeds)=
### TransformStampeds

完整名 `automsgs.msgs.geometry_msgs.TransformStampeds`；定义于 `msgs/geometry_msgs/transform_stamped.proto:31`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `transforms` | {ref}`TransformStamped <msg-automsgs-msgs-geometry-msgs-transformstamped>` | repeated | 变换列表 † |

## `msgs/geometry_msgs/twist.proto`

包：`automsgs.msgs.geometry_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-twist)=
### Twist

完整名 `automsgs.msgs.geometry_msgs.Twist`；定义于 `msgs/geometry_msgs/twist.proto:22`。

This expresses velocity in free space broken into its linear and angular parts.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `linear` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 线速度，米每秒 † |
| 2 | `angular` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 角速度，弧度每秒 † |

(msg-automsgs-msgs-geometry-msgs-twist2d)=
### Twist2D

完整名 `automsgs.msgs.geometry_msgs.Twist2D`；定义于 `msgs/geometry_msgs/twist.proto:27`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `float` | — | x 方向线速度 † |
| 2 | `y` | `float` | — | y 方向线速度 † |
| 3 | `theta` | `float` | — | 角速度 † |

## `msgs/geometry_msgs/twist_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-twiststamped)=
### TwistStamped

完整名 `automsgs.msgs.geometry_msgs.TwistStamped`；定义于 `msgs/geometry_msgs/twist_stamped.proto:23`。

A twist with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `twist` | {ref}`Twist <msg-automsgs-msgs-geometry-msgs-twist>` | — | 速度 † |

## `msgs/geometry_msgs/twist_with_covariance.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-twistwithcovariance)=
### TwistWithCovariance

完整名 `automsgs.msgs.geometry_msgs.TwistWithCovariance`；定义于 `msgs/geometry_msgs/twist_with_covariance.proto:22`。

This expresses velocity in free space with uncertainty.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `twist` | {ref}`Twist <msg-automsgs-msgs-geometry-msgs-twist>` | — | 速度 † |
| 2 | `covariance` | `double` | repeated | Row-major representation of the 6x6 covariance matrix. In order: (x, y, z, rot about X, rot about Y, rot about Z). |

## `msgs/geometry_msgs/twist_with_covariance_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-twistwithcovariancestamped)=
### TwistWithCovarianceStamped

完整名 `automsgs.msgs.geometry_msgs.TwistWithCovarianceStamped`；定义于 `msgs/geometry_msgs/twist_with_covariance_stamped.proto:23`。

This represents an estimated twist with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `twist` | {ref}`TwistWithCovariance <msg-automsgs-msgs-geometry-msgs-twistwithcovariance>` | — | 速度及协方差 † |

## `msgs/geometry_msgs/vector3.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-vector3)=
### Vector3

完整名 `automsgs.msgs.geometry_msgs.Vector3`；定义于 `msgs/geometry_msgs/vector3.proto:23`。

This represents a vector in free space. This is semantically different than a point. A vector is always anchored at the origin. When a transform is applied to a vector, only the rotational component is applied.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `x` | `double` | — | x 分量 † |
| 2 | `y` | `double` | — | y 分量 † |
| 3 | `z` | `double` | — | z 分量 † |

## `msgs/geometry_msgs/vector3_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-vector3stamped)=
### Vector3Stamped

完整名 `automsgs.msgs.geometry_msgs.Vector3Stamped`；定义于 `msgs/geometry_msgs/vector3_stamped.proto:23`。

This represents a Vector3 with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `vector` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 三分量向量 † |

## `msgs/geometry_msgs/velocity_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-velocitystamped)=
### VelocityStamped

完整名 `automsgs.msgs.geometry_msgs.VelocityStamped`；定义于 `msgs/geometry_msgs/velocity_stamped.proto:23`。

Timestamped velocity of 'body_frame_id' in 'reference_frame_id'.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间 † |
| 2 | `body_frame_id` | `string` | — | 速度所在机体坐标系 † |
| 3 | `reference_frame_id` | `string` | — | 参考坐标系 † |
| 4 | `velocity` | {ref}`Twist <msg-automsgs-msgs-geometry-msgs-twist>` | — | 速度 † |

## `msgs/geometry_msgs/visibility_graph.proto`

包：`automsgs.msgs.geometry_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-node)=
### Node

完整名 `automsgs.msgs.geometry_msgs.Node`；定义于 `msgs/geometry_msgs/visibility_graph.proto:26`。

One encoded navigation vertex and its retained connections.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | — |
| 2 | `id` | `uint32` | — | — |
| 3 | `freetype` | `uint32` | — | — |
| 4 | `position` | {ref}`automsgs.msgs.geometry_msgs.Point <msg-automsgs-msgs-geometry-msgs-point>` | — | — |
| 5 | `surface_dirs` | {ref}`automsgs.msgs.geometry_msgs.Point <msg-automsgs-msgs-geometry-msgs-point>` | repeated | — |
| 6 | `is_covered` | `bool` | — | — |
| 7 | `is_frontier` | `bool` | — | — |
| 8 | `is_navpoint` | `bool` | — | — |
| 9 | `is_boundary` | `bool` | — | — |
| 10 | `connect_nodes` | `uint32` | repeated | — |
| 11 | `poly_connects` | `uint32` | repeated | — |
| 12 | `contour_connects` | `uint32` | repeated | — |
| 13 | `trajectory_connects` | `uint32` | repeated | — |

(msg-automsgs-msgs-geometry-msgs-graph)=
### Graph

完整名 `automsgs.msgs.geometry_msgs.Graph`；定义于 `msgs/geometry_msgs/visibility_graph.proto:43`。

Encoded visibility graph published for multi-robot merge.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | — |
| 2 | `robot_id` | `uint32` | — | — |
| 3 | `nodes` | {ref}`Node <msg-automsgs-msgs-geometry-msgs-node>` | repeated | — |
| 4 | `size` | `uint32` | — | — |

## `msgs/geometry_msgs/wrench.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-wrench)=
### Wrench

完整名 `automsgs.msgs.geometry_msgs.Wrench`；定义于 `msgs/geometry_msgs/wrench.proto:22`。

This represents force in free space, separated into its linear and angular parts.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `force` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 力，牛顿 † |
| 2 | `torque` | {ref}`Vector3 <msg-automsgs-msgs-geometry-msgs-vector3>` | — | 力矩，牛米 † |

## `msgs/geometry_msgs/wrench_stamped.proto`

包：`automsgs.msgs.geometry_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-geometry-msgs-wrenchstamped)=
### WrenchStamped

完整名 `automsgs.msgs.geometry_msgs.WrenchStamped`；定义于 `msgs/geometry_msgs/wrench_stamped.proto:23`。

A wrench with reference coordinate frame and timestamp.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间戳与参考坐标系 † |
| 2 | `wrench` | {ref}`Wrench <msg-automsgs-msgs-geometry-msgs-wrench>` | — | 力与力矩 † |

## `msgs/shape_msgs/mesh.proto`

包：`automsgs.msgs.shape_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-shape-msgs-mesh)=
### Mesh

完整名 `automsgs.msgs.shape_msgs.Mesh`；定义于 `msgs/shape_msgs/mesh.proto:23`。

Definition of a polygonal mesh.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `triangles` | {ref}`MeshTriangle <msg-automsgs-msgs-shape-msgs-meshtriangle>` | repeated | List of triangles; indices refer to positions in vertices[]. |
| 2 | `vertices` | {ref}`automsgs.msgs.geometry_msgs.Point <msg-automsgs-msgs-geometry-msgs-point>` | repeated | Vertices that make up the mesh. |

## `msgs/shape_msgs/mesh_triangle.proto`

包：`automsgs.msgs.shape_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-shape-msgs-meshtriangle)=
### MeshTriangle

完整名 `automsgs.msgs.shape_msgs.MeshTriangle`；定义于 `msgs/shape_msgs/mesh_triangle.proto:20`。

Definition of a triangle's vertices by index into a vertex array.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `vertex_indices` | `uint32` | repeated | length 3 |

## `msgs/shape_msgs/plane.proto`

包：`automsgs.msgs.shape_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-shape-msgs-plane)=
### Plane

完整名 `automsgs.msgs.shape_msgs.Plane`；定义于 `msgs/shape_msgs/plane.proto:20`。

Representation of a plane, using ax + by + cz + d = 0.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `coef` | `double` | repeated | Coefficients a, b, c, d. length 4 |

## `msgs/shape_msgs/solid_primitive.proto`

包：`automsgs.msgs.shape_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-shape-msgs-solidprimitive)=
### SolidPrimitive

完整名 `automsgs.msgs.shape_msgs.SolidPrimitive`；定义于 `msgs/shape_msgs/solid_primitive.proto:22`。

Defines primitive solid shapes.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `type` | `Type` | — | 基本体类型枚举 † |
| 2 | `dimensions` | `double` | repeated | Dimensions of the shape. At most 3 elements are used. |
| 3 | `polygon` | {ref}`automsgs.msgs.geometry_msgs.Polygon <msg-automsgs-msgs-geometry-msgs-polygon>` | — | Polygon base used when type is PRISM. |

(msg-automsgs-msgs-shape-msgs-solidprimitive-type)=
### 枚举 Type

完整名 `automsgs.msgs.shape_msgs.SolidPrimitive.Type`；定义于 `msgs/shape_msgs/solid_primitive.proto:24`。

Primitive type.

| 值 | 数值 |
|---|---|
| `TYPE_UNKNOWN` | 0 |
| `BOX` | 1 |
| `SPHERE` | 2 |
| `CYLINDER` | 3 |
| `CONE` | 4 |
| `PRISM` | 5 |

## `msgs/tf2_msgs/tf2_error.proto`

包：`automsgs.msgs.tf2_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-tf2-msgs-tf2error)=
### TF2Error

完整名 `automsgs.msgs.tf2_msgs.TF2Error`；定义于 `msgs/tf2_msgs/tf2_error.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error` | {ref}`Error <msg-automsgs-msgs-tf2-msgs-tf2error-error>` | — | 错误码枚举 † |
| 2 | `error_string` | `string` | — | 错误说明 † |

(msg-automsgs-msgs-tf2-msgs-tf2error-error)=
### 枚举 Error

完整名 `automsgs.msgs.tf2_msgs.TF2Error.Error`；定义于 `msgs/tf2_msgs/tf2_error.proto:20`。

| 值 | 数值 |
|---|---|
| `NO_ERROR` | 0 |
| `LOOKUP_ERROR` | 1 |
| `CONNECTIVITY_ERROR` | 2 |
| `EXTRAPOLATION_ERROR` | 3 |
| `INVALID_ARGUMENT_ERROR` | 4 |
| `TIMEOUT_ERROR` | 5 |
| `TRANSFORM_ERROR` | 6 |

## `msgs/tf2_msgs/tf_message.proto`

包：`automsgs.msgs.tf2_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-tf2-msgs-tfmessage)=
### TFMessage

完整名 `automsgs.msgs.tf2_msgs.TFMessage`；定义于 `msgs/tf2_msgs/tf_message.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `transforms` | {ref}`automsgs.msgs.geometry_msgs.TransformStamped <msg-automsgs-msgs-geometry-msgs-transformstamped>` | repeated | 变换列表 † |

## `msgs/trajectory_msgs/joint_trajectory.proto`

包：`automsgs.msgs.trajectory_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-trajectory-msgs-jointtrajectory)=
### JointTrajectory

完整名 `automsgs.msgs.trajectory_msgs.JointTrajectory`；定义于 `msgs/trajectory_msgs/joint_trajectory.proto:23`。

Joint trajectory for a set of joints.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | Coordinate frame and reference time for durations. |
| 2 | `joint_names` | `string` | repeated | Names of the active joints, ordered as in the points below. |
| 3 | `points` | {ref}`JointTrajectoryPoint <msg-automsgs-msgs-trajectory-msgs-jointtrajectorypoint>` | repeated | Trajectory points along the path. |

## `msgs/trajectory_msgs/joint_trajectory_point.proto`

包：`automsgs.msgs.trajectory_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-trajectory-msgs-jointtrajectorypoint)=
### JointTrajectoryPoint

完整名 `automsgs.msgs.trajectory_msgs.JointTrajectoryPoint`；定义于 `msgs/trajectory_msgs/joint_trajectory_point.proto:22`。

Single trajectory point for a set of joints.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `positions` | `double` | repeated | 各关节位置 † |
| 2 | `velocities` | `double` | repeated | 各关节速度 † |
| 3 | `accelerations` | `double` | repeated | 各关节加速度 † |
| 4 | `effort` | `double` | repeated | 各关节力矩或力 † |
| 5 | `time_from_start` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 相对轨迹起点的时刻 † |

## `msgs/trajectory_msgs/multi_dof_joint_trajectory.proto`

包：`automsgs.msgs.trajectory_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectory)=
### MultiDOFJointTrajectory

完整名 `automsgs.msgs.trajectory_msgs.MultiDOFJointTrajectory`；定义于 `msgs/trajectory_msgs/multi_dof_joint_trajectory.proto:23`。

Multi-DOF joint trajectory (each point is a transform).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | {ref}`automsgs.msgs.std_msgs.Header <msg-automsgs-msgs-std-msgs-header>` | — | 时间与坐标系 † |
| 2 | `joint_names` | `string` | repeated | Names of the joints, ordered as in each point. |
| 3 | `points` | {ref}`MultiDOFJointTrajectoryPoint <msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectorypoint>` | repeated | Points along the trajectory. |

## `msgs/trajectory_msgs/multi_dof_joint_trajectory_point.proto`

包：`automsgs.msgs.trajectory_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectorypoint)=
### MultiDOFJointTrajectoryPoint

完整名 `automsgs.msgs.trajectory_msgs.MultiDOFJointTrajectoryPoint`；定义于 `msgs/trajectory_msgs/multi_dof_joint_trajectory_point.proto:24`。

Multi-DOF joint trajectory point (poses, velocities, accelerations).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `transforms` | {ref}`automsgs.msgs.geometry_msgs.Transform <msg-automsgs-msgs-geometry-msgs-transform>` | repeated | 各自由度变换 † |
| 2 | `velocities` | {ref}`automsgs.msgs.geometry_msgs.Twist <msg-automsgs-msgs-geometry-msgs-twist>` | repeated | 各自由度速度 † |
| 3 | `accelerations` | {ref}`automsgs.msgs.geometry_msgs.Twist <msg-automsgs-msgs-geometry-msgs-twist>` | repeated | 各自由度加速度 † |
| 4 | `time_from_start` | {ref}`automsgs.msgs.builtin_interfaces.Duration <msg-automsgs-msgs-builtin-interfaces-duration>` | — | 相对轨迹起点的时刻 † |
