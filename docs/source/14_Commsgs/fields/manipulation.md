# 机械臂

覆盖 54 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/moveit_msgs/allowed_collision_entry.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-allowedcollisionentry)=
### AllowedCollisionEntry

完整名 `automsgs.msgs.moveit_msgs.AllowedCollisionEntry`；定义于 `msgs/moveit_msgs/allowed_collision_entry.proto:21`。

One row of the allowed-collision matrix.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `enabled` | `bool` | repeated | 与 entry_names 对齐的布尔数组，true 表示允许碰撞 † |

## `msgs/moveit_msgs/allowed_collision_matrix.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-allowedcollisionmatrix)=
### AllowedCollisionMatrix

完整名 `automsgs.msgs.moveit_msgs.AllowedCollisionMatrix`；定义于 `msgs/moveit_msgs/allowed_collision_matrix.proto:22`。

Symmetric allowed-collision matrix plus per-name defaults.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `entry_names` | `string` | repeated | 参与判定的对象名 † |
| 2 | `entry_values` | [`AllowedCollisionEntry`](manipulation.md#msg-automsgs-msgs-moveit-msgs-allowedcollisionentry) | repeated | 每行一份布尔数组 † |
| 3 | `default_entry_names` | `string` | repeated | 未显式登记的对象名 † |
| 4 | `default_entry_values` | `bool` | repeated | 对应默认是否允许碰撞 † |

## `msgs/moveit_msgs/attached_collision_object.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-attachedcollisionobject)=
### AttachedCollisionObject

完整名 `automsgs.msgs.moveit_msgs.AttachedCollisionObject`；定义于 `msgs/moveit_msgs/attached_collision_object.proto:23`。

Collision object attached to a robot link.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `link_name` | `string` | — | 附着到哪个连杆 † |
| 2 | `object` | [`CollisionObject`](manipulation.md#msg-automsgs-msgs-moveit-msgs-collisionobject) | — | 被附着的碰撞对象 † |
| 3 | `touch_links` | `string` | repeated | 允许接触的连杆 † |
| 4 | `detach_posture` | [`automsgs.msgs.trajectory_msgs.JointTrajectory`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectory) | — | 脱离时的姿态 † |
| 5 | `weight` | `float` | — | 重量，千克 † |

## `msgs/moveit_msgs/bounding_volume.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-boundingvolume)=
### BoundingVolume

完整名 `automsgs.msgs.moveit_msgs.BoundingVolume`；定义于 `msgs/moveit_msgs/bounding_volume.proto:24`。

Volume in 3D defined as a union of primitives and meshes.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `primitives` | [`automsgs.msgs.shape_msgs.SolidPrimitive`](geometry.md#msg-automsgs-msgs-shape-msgs-solidprimitive) | repeated | 基本体列表 † |
| 2 | `primitive_poses` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 基本体位姿，与 primitives 对齐 † |
| 3 | `meshes` | [`automsgs.msgs.shape_msgs.Mesh`](geometry.md#msg-automsgs-msgs-shape-msgs-mesh) | repeated | 网格列表 † |
| 4 | `mesh_poses` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 网格位姿，与 meshes 对齐 † |

## `msgs/moveit_msgs/cartesian_point.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-cartesianpoint)=
### CartesianPoint

完整名 `automsgs.msgs.moveit_msgs.CartesianPoint`；定义于 `msgs/moveit_msgs/cartesian_point.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 笛卡尔位姿 † |
| 2 | `velocity` | [`automsgs.msgs.geometry_msgs.Twist`](geometry.md#msg-automsgs-msgs-geometry-msgs-twist) | — | 速度 † |
| 3 | `acceleration` | [`automsgs.msgs.geometry_msgs.Accel`](geometry.md#msg-automsgs-msgs-geometry-msgs-accel) | — | 加速度 † |

## `msgs/moveit_msgs/cartesian_trajectory.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-cartesiantrajectory)=
### CartesianTrajectory

完整名 `automsgs.msgs.moveit_msgs.CartesianTrajectory`；定义于 `msgs/moveit_msgs/cartesian_trajectory.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `tracked_frame` | `string` | — | 被跟踪的坐标系 † |
| 3 | `points` | [`CartesianTrajectoryPoint`](manipulation.md#msg-automsgs-msgs-moveit-msgs-cartesiantrajectorypoint) | repeated | 笛卡尔轨迹点 † |

## `msgs/moveit_msgs/cartesian_trajectory_point.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-cartesiantrajectorypoint)=
### CartesianTrajectoryPoint

完整名 `automsgs.msgs.moveit_msgs.CartesianTrajectoryPoint`；定义于 `msgs/moveit_msgs/cartesian_trajectory_point.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `point` | [`CartesianPoint`](manipulation.md#msg-automsgs-msgs-moveit-msgs-cartesianpoint) | — | 轨迹点 † |
| 2 | `time_from_start` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 相对起点的时刻 † |

## `msgs/moveit_msgs/collision_object.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-collisionobject)=
### CollisionObject

完整名 `automsgs.msgs.moveit_msgs.CollisionObject`；定义于 `msgs/moveit_msgs/collision_object.proto:27`。

Collision object (MoveIt collision_object analogue). Reuses shape/geometry msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 对象标识 † |
| 3 | `operation` | [`Operation`](manipulation.md#msg-automsgs-msgs-moveit-msgs-collisionobject-operation) | — | 操作枚举：添加、删除、追加、移动 † |
| 4 | `primitives` | [`automsgs.msgs.shape_msgs.SolidPrimitive`](geometry.md#msg-automsgs-msgs-shape-msgs-solidprimitive) | repeated | 基本体 † |
| 5 | `primitive_poses` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 基本体位姿 † |
| 6 | `meshes` | [`automsgs.msgs.shape_msgs.Mesh`](geometry.md#msg-automsgs-msgs-shape-msgs-mesh) | repeated | 网格 † |
| 7 | `mesh_poses` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 网格位姿 † |
| 8 | `planes` | [`automsgs.msgs.shape_msgs.Plane`](geometry.md#msg-automsgs-msgs-shape-msgs-plane) | repeated | 平面 † |
| 9 | `plane_poses` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 平面位姿 † |
| 10 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 整体位姿 † |
| 11 | `subframe_names` | `string` | repeated | 子框架名 † |
| 12 | `subframe_poses` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 子框架位姿 † |
| 13 | `type` | [`automsgs.msgs.vision_msgs.ObjectType`](vision.md#msg-automsgs-msgs-vision-msgs-objecttype) | — | 物体类型 † |

(msg-automsgs-msgs-moveit-msgs-collisionobject-operation)=
### 枚举 Operation

完整名 `automsgs.msgs.moveit_msgs.CollisionObject.Operation`；定义于 `msgs/moveit_msgs/collision_object.proto:28`。

| 值 | 数值 |
|---|---|
| `ADD` | 0 |
| `REMOVE` | 1 |
| `APPEND` | 2 |
| `MOVE` | 3 |

## `msgs/moveit_msgs/constraint_eval_result.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-constraintevalresult)=
### ConstraintEvalResult

完整名 `automsgs.msgs.moveit_msgs.ConstraintEvalResult`；定义于 `msgs/moveit_msgs/constraint_eval_result.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | `bool` | — | 约束是否满足 † |
| 2 | `distance` | `double` | — | 违约距离 † |

## `msgs/moveit_msgs/constraints.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-constraints)=
### Constraints

完整名 `automsgs.msgs.moveit_msgs.Constraints`；定义于 `msgs/moveit_msgs/constraints.proto:25`。

A list of motion planning constraints. All must be satisfied.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 约束集名 † |
| 2 | `joint_constraints` | [`JointConstraint`](manipulation.md#msg-automsgs-msgs-moveit-msgs-jointconstraint) | repeated | 关节约束 † |
| 3 | `position_constraints` | [`PositionConstraint`](manipulation.md#msg-automsgs-msgs-moveit-msgs-positionconstraint) | repeated | 位置约束 † |
| 4 | `orientation_constraints` | [`OrientationConstraint`](manipulation.md#msg-automsgs-msgs-moveit-msgs-orientationconstraint) | repeated | 朝向约束 † |
| 5 | `visibility_constraints` | [`VisibilityConstraint`](manipulation.md#msg-automsgs-msgs-moveit-msgs-visibilityconstraint) | repeated | 可见性约束 † |

## `msgs/moveit_msgs/contact_information.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-contactinformation)=
### ContactInformation

完整名 `automsgs.msgs.moveit_msgs.ContactInformation`；定义于 `msgs/moveit_msgs/contact_information.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `position` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 接触点 † |
| 3 | `normal` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 接触法向 † |
| 4 | `depth` | `double` | — | 穿透深度，米 † |
| 5 | `contact_body_1` | `string` | — | 接触体一 † |
| 6 | `body_type_1` | `uint32` | — | 接触体一类型码 † |
| 7 | `contact_body_2` | `string` | — | 接触体二 † |
| 8 | `body_type_2` | `uint32` | — | 接触体二类型码 † |

(msg-automsgs-msgs-moveit-msgs-contactinformation-bodytype)=
### 枚举 BodyType

完整名 `automsgs.msgs.moveit_msgs.ContactInformation.BodyType`；定义于 `msgs/moveit_msgs/contact_information.proto:24`。

| 值 | 数值 |
|---|---|
| `ROBOT_LINK` | 0 |
| `WORLD_OBJECT` | 1 |
| `ROBOT_ATTACHED` | 2 |

## `msgs/moveit_msgs/cost_source.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-costsource)=
### CostSource

完整名 `automsgs.msgs.moveit_msgs.CostSource`；定义于 `msgs/moveit_msgs/cost_source.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `cost_density` | `double` | — | 代价密度 † |
| 2 | `aabb_min` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 代价区域最小角 † |
| 3 | `aabb_max` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 代价区域最大角 † |

## `msgs/moveit_msgs/display_robot_state.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-displayrobotstate)=
### DisplayRobotState

完整名 `automsgs.msgs.moveit_msgs.DisplayRobotState`；定义于 `msgs/moveit_msgs/display_robot_state.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `state` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 要显示的机器人状态 † |
| 2 | `highlight_links` | [`ObjectColor`](manipulation.md#msg-automsgs-msgs-moveit-msgs-objectcolor) | repeated | 高亮连杆及颜色 † |
| 3 | `hide` | `bool` | — | 是否隐藏其余部分 † |

## `msgs/moveit_msgs/display_trajectory.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-displaytrajectory)=
### DisplayTrajectory

完整名 `automsgs.msgs.moveit_msgs.DisplayTrajectory`；定义于 `msgs/moveit_msgs/display_trajectory.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `model_id` | `string` | — | 机器人模型标识 † |
| 2 | `trajectory` | [`RobotTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robottrajectory) | repeated | 要显示的轨迹 † |
| 3 | `trajectory_start` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 轨迹起点状态 † |

## `msgs/moveit_msgs/generic_trajectory.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-generictrajectory)=
### GenericTrajectory

完整名 `automsgs.msgs.moveit_msgs.GenericTrajectory`；定义于 `msgs/moveit_msgs/generic_trajectory.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `joint_trajectory` | [`automsgs.msgs.trajectory_msgs.JointTrajectory`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectory) | repeated | 关节空间轨迹 † |
| 3 | `cartesian_trajectory` | [`CartesianTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-cartesiantrajectory) | repeated | 笛卡尔空间轨迹 † |

## `msgs/moveit_msgs/grasp.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-grasp)=
### Grasp

完整名 `automsgs.msgs.moveit_msgs.Grasp`；定义于 `msgs/moveit_msgs/grasp.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 抓取标识 † |
| 2 | `pre_grasp_posture` | [`automsgs.msgs.trajectory_msgs.JointTrajectory`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectory) | — | 抓取前手爪姿态 † |
| 3 | `grasp_posture` | [`automsgs.msgs.trajectory_msgs.JointTrajectory`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectory) | — | 抓取时手爪姿态 † |
| 4 | `grasp_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 抓取位姿 † |
| 5 | `grasp_quality` | `double` | — | 抓取质量评分 † |
| 6 | `pre_grasp_approach` | [`GripperTranslation`](manipulation.md#msg-automsgs-msgs-moveit-msgs-grippertranslation) | — | 抓取前接近运动 † |
| 7 | `post_grasp_retreat` | [`GripperTranslation`](manipulation.md#msg-automsgs-msgs-moveit-msgs-grippertranslation) | — | 抓取后退避运动 † |
| 8 | `post_place_retreat` | [`GripperTranslation`](manipulation.md#msg-automsgs-msgs-moveit-msgs-grippertranslation) | — | 放置后退避运动 † |
| 9 | `max_contact_force` | `float` | — | 最大接触力 † |
| 10 | `allowed_touch_objects` | `string` | repeated | 允许接触的物体 † |

## `msgs/moveit_msgs/gripper_translation.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-grippertranslation)=
### GripperTranslation

完整名 `automsgs.msgs.moveit_msgs.GripperTranslation`；定义于 `msgs/moveit_msgs/gripper_translation.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `direction` | [`automsgs.msgs.geometry_msgs.Vector3Stamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3stamped) | — | 接近方向 † |
| 2 | `desired_distance` | `float` | — | 期望移动距离，米 † |
| 3 | `min_distance` | `float` | — | 最小移动距离，米 † |

## `msgs/moveit_msgs/joint_constraint.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-jointconstraint)=
### JointConstraint

完整名 `automsgs.msgs.moveit_msgs.JointConstraint`；定义于 `msgs/moveit_msgs/joint_constraint.proto:21`。

Constrain a joint position to [position - tolerance_below, position + tolerance_above].

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `joint_name` | `string` | — | 关节名 † |
| 2 | `position` | `double` | — | 目标位置，弧度或米 † |
| 3 | `tolerance_above` | `double` | — | 上容差 † |
| 4 | `tolerance_below` | `double` | — | 下容差 † |
| 5 | `weight` | `double` | — | 权重 † |

## `msgs/moveit_msgs/joint_limits.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-jointlimits)=
### JointLimits

完整名 `automsgs.msgs.moveit_msgs.JointLimits`；定义于 `msgs/moveit_msgs/joint_limits.proto:22`。

Position / velocity / acceleration / jerk limits for one joint. Fields 1-5 keep the existing automsgs layout; 6+ match ROS JointLimits extras.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `min_position` | `double` | — | 最小位置 † |
| 2 | `max_position` | `double` | — | 最大位置 † |
| 3 | `max_velocity` | `double` | — | 最大速度 † |
| 4 | `max_acceleration` | `double` | — | 最大加速度 † |
| 5 | `has_position_limits` | `bool` | — | 是否有限位 † |
| 6 | `joint_name` | `string` | — | 关节名 † |
| 7 | `has_velocity_limits` | `bool` | — | 是否有限速 † |
| 8 | `has_acceleration_limits` | `bool` | — | 是否有限加速度 † |
| 9 | `has_jerk_limits` | `bool` | — | 是否有限加加速度 † |
| 10 | `max_jerk` | `double` | — | 最大加加速度 † |

## `msgs/moveit_msgs/joint_model.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-jointmodel)=
### JointModel

完整名 `automsgs.msgs.moveit_msgs.JointModel`；定义于 `msgs/moveit_msgs/joint_model.proto:24`。

URDF-derived joint description including limits, axis, origin, and mimic.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 关节名 † |
| 2 | `type` | `string` | — | revolute / continuous / prismatic / fixed |
| 3 | `parent_link` | `string` | — | 父连杆 † |
| 4 | `child_link` | `string` | — | 子连杆 † |
| 5 | `limits` | [`JointLimits`](manipulation.md#msg-automsgs-msgs-moveit-msgs-jointlimits) | — | 关节限位 † |
| 6 | `mimic_joint` | `string` | — | 被模仿的关节 † |
| 7 | `mimic_factor` | `double` | — | 模仿比例 † |
| 8 | `mimic_offset` | `double` | — | 模仿偏移 † |
| 9 | `axis` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 转轴方向 † |
| 10 | `origin` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 关节原点位姿 † |

## `msgs/moveit_msgs/joint_model_group.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-jointmodelgroup)=
### JointModelGroup

完整名 `automsgs.msgs.moveit_msgs.JointModelGroup`；定义于 `msgs/moveit_msgs/joint_model_group.proto:21`。

Planning group: joints, links, and optional chain frames.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 规划组名 † |
| 2 | `joint_names` | `string` | repeated | 组内关节 † |
| 3 | `link_names` | `string` | repeated | 组内连杆 † |
| 4 | `base_frame` | `string` | — | 基座坐标系 † |
| 5 | `tip_frame` | `string` | — | 末端坐标系 † |
| 6 | `is_chain` | `bool` | — | 是否为串联链 † |

## `msgs/moveit_msgs/kinematic_solver_info.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-kinematicsolverinfo)=
### KinematicSolverInfo

完整名 `automsgs.msgs.moveit_msgs.KinematicSolverInfo`；定义于 `msgs/moveit_msgs/kinematic_solver_info.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `joint_names` | `string` | repeated | 求解器支持的关节 † |
| 2 | `limits` | [`JointLimits`](manipulation.md#msg-automsgs-msgs-moveit-msgs-jointlimits) | repeated | 对应限位 † |
| 3 | `link_names` | `string` | repeated | 求解器支持的连杆 † |

## `msgs/moveit_msgs/link_model.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-linkmodel)=
### LinkModel

完整名 `automsgs.msgs.moveit_msgs.LinkModel`；定义于 `msgs/moveit_msgs/link_model.proto:21`。

Link identity and its parent joint name.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 连杆名 † |
| 2 | `parent_joint` | `string` | — | 父关节名 † |

## `msgs/moveit_msgs/link_padding.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-linkpadding)=
### LinkPadding

完整名 `automsgs.msgs.moveit_msgs.LinkPadding`；定义于 `msgs/moveit_msgs/link_padding.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `link_name` | `string` | — | 连杆名 † |
| 2 | `padding` | `double` | — | 碰撞外扩距离，米 † |

## `msgs/moveit_msgs/link_scale.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-linkscale)=
### LinkScale

完整名 `automsgs.msgs.moveit_msgs.LinkScale`；定义于 `msgs/moveit_msgs/link_scale.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `link_name` | `string` | — | 连杆名 † |
| 2 | `scale` | `double` | — | 碰撞体缩放系数 † |

## `msgs/moveit_msgs/motion_plan.proto`

包：`automsgs.msgs.moveit_msgs`。0 个消息、0 个枚举。

## `msgs/moveit_msgs/motion_plan_detailed_response.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-motionplandetailedresponse)=
### MotionPlanDetailedResponse

完整名 `automsgs.msgs.moveit_msgs.MotionPlanDetailedResponse`；定义于 `msgs/moveit_msgs/motion_plan_detailed_response.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `trajectory_start` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 规划起点状态 † |
| 2 | `group_name` | `string` | — | 规划组 † |
| 3 | `trajectory` | [`RobotTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robottrajectory) | repeated | 候选轨迹列表 † |
| 4 | `description` | `string` | repeated | 各候选说明 † |
| 5 | `processing_time` | `double` | repeated | 各阶段耗时 † |
| 6 | `error_code` | [`MoveItErrorCodes`](manipulation.md#msg-automsgs-msgs-moveit-msgs-moveiterrorcodes) | — | 错误码 † |

## `msgs/moveit_msgs/motion_plan_request.proto`

包：`automsgs.msgs.moveit_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-cartesianpathoptions)=
### CartesianPathOptions

完整名 `automsgs.msgs.moveit_msgs.CartesianPathOptions`；定义于 `msgs/moveit_msgs/motion_plan_request.proto:29`。

Cartesian interpolation in the planning group's base frame. Zero steps use planner defaults. Zero thresholds disable the respective checks.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `max_step` | `double` | — | meters |
| 2 | `max_rotation_step` | `double` | — | radians |
| 3 | `jump_threshold` | `double` | — | multiple of mean joint-space step |
| 4 | `revolute_jump_threshold` | `double` | — | radians |
| 5 | `prismatic_jump_threshold` | `double` | — | meters |
| 6 | `translational_precision` | `double` | — | Zero selects the default Cartesian midpoint precision. meters, default 0.001 |
| 7 | `rotational_precision` | `double` | — | radians, default 0.01 |
| 8 | `max_resolution` | `double` | — | fraction of one waypoint segment, default 1e-5 |

(msg-automsgs-msgs-moveit-msgs-motionplanrequest)=
### MotionPlanRequest

完整名 `automsgs.msgs.moveit_msgs.MotionPlanRequest`；定义于 `msgs/moveit_msgs/motion_plan_request.proto:44`。

Motion plan request. Fields 1-12 keep the existing automsgs layout used by motion_plan_message_conversion; 13+ match ROS MotionPlanRequest extras.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `group_name` | `string` | — | 规划组 † |
| 2 | `planner_id` | `string` | — | 规划器 id † |
| 3 | `start_state` | [`automsgs.msgs.sensor_msgs.JointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-jointstate) | — | 起点关节状态 † |
| 4 | `goal_state` | [`automsgs.msgs.sensor_msgs.JointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-jointstate) | — | 目标关节状态 † |
| 5 | `goal_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标末端位姿 † |
| 7 | `cartesian_waypoints` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | 笛卡尔路径点 † |
| 8 | `allowed_planning_time` | `double` | — | 允许规划时间，秒 † |
| 9 | `num_planning_attempts` | `int32` | — | 规划尝试次数 † |
| 10 | `max_velocity_scaling_factor` | `double` | — | 速度缩放上限，0 到 1 † |
| 11 | `max_acceleration_scaling_factor` | `double` | — | 加速度缩放上限，0 到 1 † |
| 12 | `path_constraints` | [`Constraints`](manipulation.md#msg-automsgs-msgs-moveit-msgs-constraints) | — | 路径约束 † |
| 13 | `workspace_parameters` | [`WorkspaceParameters`](manipulation.md#msg-automsgs-msgs-moveit-msgs-workspaceparameters) | — | 工作空间范围 † |
| 14 | `start_robot_state` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 起点完整状态 † |
| 15 | `goal_constraints` | [`Constraints`](manipulation.md#msg-automsgs-msgs-moveit-msgs-constraints) | repeated | 目标约束集 † |
| 16 | `trajectory_constraints` | [`TrajectoryConstraints`](manipulation.md#msg-automsgs-msgs-moveit-msgs-trajectoryconstraints) | — | 轨迹约束 † |
| 17 | `reference_trajectories` | [`GenericTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-generictrajectory) | repeated | 参考轨迹 † |
| 18 | `pipeline_id` | `string` | — | 规划流水线 id † |
| 19 | `cartesian_speed_limited_link` | `string` | — | 笛卡尔限速参考连杆 † |
| 20 | `max_cartesian_speed` | `double` | — | 最大笛卡尔速度 † |
| 21 | `smoothness_level` | `double` | — | 平滑等级 † |
| 22 | `cartesian_options` | [`CartesianPathOptions`](manipulation.md#msg-automsgs-msgs-moveit-msgs-cartesianpathoptions) | — | 笛卡尔插值的步长、跳变与精度阈值；仅笛卡尔类规划器读取 † |
| 23 | `trajectory_optimizers` | `string` | repeated | Ordered joint-path refinement stages before retiming (chomp, stomp). |

保留字段：`6`, `"has_goal_pose"`。

## `msgs/moveit_msgs/motion_plan_response.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-motionplanresponse)=
### MotionPlanResponse

完整名 `automsgs.msgs.moveit_msgs.MotionPlanResponse`；定义于 `msgs/moveit_msgs/motion_plan_response.proto:25`。

Motion plan response. Fields 1-5 keep the existing automsgs layout; 6+ match ROS extras.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `success` | `bool` | — | 是否成功 † |
| 2 | `error_code` | [`MoveItErrorCodes`](manipulation.md#msg-automsgs-msgs-moveit-msgs-moveiterrorcodes) | — | 错误码 † |
| 3 | `error` | `string` | — | 错误说明 † |
| 4 | `trajectory` | [`RobotTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robottrajectory) | — | 规划结果轨迹 † |
| 5 | `planning_time` | `double` | — | 规划耗时 † |
| 6 | `trajectory_start` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 规划起点状态 † |
| 7 | `group_name` | `string` | — | 规划组 † |
| 8 | `cartesian_fraction` | `double` | — | completed waypoint segments / requested segments |

## `msgs/moveit_msgs/motion_sequence_item.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-motionsequenceitem)=
### MotionSequenceItem

完整名 `automsgs.msgs.moveit_msgs.MotionSequenceItem`；定义于 `msgs/moveit_msgs/motion_sequence_item.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `req` | [`MotionPlanRequest`](manipulation.md#msg-automsgs-msgs-moveit-msgs-motionplanrequest) | — | 单段规划请求 † |
| 2 | `blend_radius` | `double` | — | 与下一段的过渡半径，米 † |

## `msgs/moveit_msgs/motion_sequence_request.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-motionsequencerequest)=
### MotionSequenceRequest

完整名 `automsgs.msgs.moveit_msgs.MotionSequenceRequest`；定义于 `msgs/moveit_msgs/motion_sequence_request.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `items` | [`MotionSequenceItem`](manipulation.md#msg-automsgs-msgs-moveit-msgs-motionsequenceitem) | repeated | 按顺序执行的规划段 † |

## `msgs/moveit_msgs/motion_sequence_response.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-motionsequenceresponse)=
### MotionSequenceResponse

完整名 `automsgs.msgs.moveit_msgs.MotionSequenceResponse`；定义于 `msgs/moveit_msgs/motion_sequence_response.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `error_code` | [`MoveItErrorCodes`](manipulation.md#msg-automsgs-msgs-moveit-msgs-moveiterrorcodes) | — | 错误码 † |
| 2 | `sequence_start` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 序列起点状态 † |
| 3 | `planned_trajectories` | [`RobotTrajectory`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robottrajectory) | repeated | 各段规划结果 † |
| 4 | `planning_time` | `double` | — | 总规划耗时 † |

## `msgs/moveit_msgs/move_it_error_codes.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-moveiterrorcodes)=
### MoveItErrorCodes

完整名 `automsgs.msgs.moveit_msgs.MoveItErrorCodes`；定义于 `msgs/moveit_msgs/move_it_error_codes.proto:23`。

MoveIt-compatible error codes on the automsgs wire (MotionPlanResponse). Internal manipulation codes live in automanip/automanip/proto/error_codes.proto; map at the module boundary (motion_plan_message_conversion). Do not use as StatusCode.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `val` | `Code` | — | 错误码枚举值 † |
| 2 | `message` | `string` | — | 错误说明 † |
| 3 | `source` | `string` | — | 错误来源 † |

(msg-automsgs-msgs-moveit-msgs-moveiterrorcodes-code)=
### 枚举 Code

完整名 `automsgs.msgs.moveit_msgs.MoveItErrorCodes.Code`；定义于 `msgs/moveit_msgs/move_it_error_codes.proto:24`。

| 值 | 数值 |
|---|---|
| `INVALID_PLANNING_SCENE` | -32 |
| `NO_IK_SOLUTION` | -31 |
| `ABORT` | -30 |
| `CRASH` | -29 |
| `UNRECOGNIZED_GOAL_TYPE` | -28 |
| `GOAL_STATE_INVALID` | -27 |
| `START_STATE_INVALID` | -26 |
| `COMMUNICATION_FAILURE` | -25 |
| `SENSOR_INFO_STALE` | -24 |
| `ROBOT_STATE_STALE` | -23 |
| `COLLISION_CHECKING_UNAVAILABLE` | -22 |
| `FRAME_TRANSFORM_FAILURE` | -21 |
| `INVALID_OBJECT_NAME` | -19 |
| `INVALID_LINK_NAME` | -18 |
| `INVALID_ROBOT_STATE` | -17 |
| `INVALID_GOAL_CONSTRAINTS` | -16 |
| `INVALID_GROUP_NAME` | -15 |
| `GOAL_CONSTRAINTS_BADLY_DEFINED` | -14 |
| `GOAL_CONSTRAINTS_VIOLATED` | -14 |
| `GOAL_VIOLATES_PATH_CONSTRAINTS` | -13 |
| `GOAL_IN_COLLISION` | -12 |
| `START_STATE_VIOLATES_PATH_CONSTRAINTS` | -11 |
| `START_STATE_IN_COLLISION` | -10 |
| `PREEMPTED` | -7 |
| `TIMED_OUT` | -6 |
| `UNABLE_TO_AQUIRE_SENSOR_DATA` | -5 |
| `CONTROL_FAILED` | -4 |
| `MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE` | -3 |
| `INVALID_MOTION_PLAN` | -2 |
| `PLANNING_FAILED` | -1 |
| `CODE_UNSPECIFIED` | 0 |
| `UNDEFINED` | 0 |
| `SUCCESS` | 1 |
| `FAILURE` | 99999 |

## `msgs/moveit_msgs/object_color.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-objectcolor)=
### ObjectColor

完整名 `automsgs.msgs.moveit_msgs.ObjectColor`；定义于 `msgs/moveit_msgs/object_color.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 对象标识 † |
| 2 | `color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 颜色 † |

## `msgs/moveit_msgs/orientation_constraint.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-orientationconstraint)=
### OrientationConstraint

完整名 `automsgs.msgs.moveit_msgs.OrientationConstraint`；定义于 `msgs/moveit_msgs/orientation_constraint.proto:26`。

Orientation constraint. Fields 1-4 keep the existing automsgs layout used by constraint_samplers; 5+ match ROS OrientationConstraint extras.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `link_name` | `string` | — | 受约束连杆 † |
| 2 | `target` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 参考位姿 † |
| 3 | `tolerance` | `double` | — | 默认容差 † |
| 4 | `weight` | `double` | — | 权重 † |
| 5 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 6 | `orientation` | [`automsgs.msgs.geometry_msgs.Quaternion`](geometry.md#msg-automsgs-msgs-geometry-msgs-quaternion) | — | 目标朝向 † |
| 7 | `absolute_x_axis_tolerance` | `double` | — | x 轴角容差，弧度 † |
| 8 | `absolute_y_axis_tolerance` | `double` | — | y 轴角容差，弧度 † |
| 9 | `absolute_z_axis_tolerance` | `double` | — | z 轴角容差，弧度 † |
| 10 | `parameterization` | [`Parameterization`](manipulation.md#msg-automsgs-msgs-moveit-msgs-orientationconstraint-parameterization) | — | 姿态参数化方式 † |

(msg-automsgs-msgs-moveit-msgs-orientationconstraint-parameterization)=
### 枚举 Parameterization

完整名 `automsgs.msgs.moveit_msgs.OrientationConstraint.Parameterization`；定义于 `msgs/moveit_msgs/orientation_constraint.proto:27`。

| 值 | 数值 |
|---|---|
| `XYZ_EULER_ANGLES` | 0 |
| `ROTATION_VECTOR` | 1 |

## `msgs/moveit_msgs/oriented_bounding_box.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-orientedboundingbox)=
### OrientedBoundingBox

完整名 `automsgs.msgs.moveit_msgs.OrientedBoundingBox`；定义于 `msgs/moveit_msgs/oriented_bounding_box.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 包围盒位姿 † |
| 2 | `extents` | [`automsgs.msgs.geometry_msgs.Point32`](geometry.md#msg-automsgs-msgs-geometry-msgs-point32) | — | 三轴半径 † |

## `msgs/moveit_msgs/pipeline_state.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-pipelinestate)=
### PipelineState

完整名 `automsgs.msgs.moveit_msgs.PipelineState`；定义于 `msgs/moveit_msgs/pipeline_state.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | [`MotionPlanRequest`](manipulation.md#msg-automsgs-msgs-moveit-msgs-motionplanrequest) | — | 规划请求 † |
| 2 | `response` | [`MotionPlanResponse`](manipulation.md#msg-automsgs-msgs-moveit-msgs-motionplanresponse) | — | 规划响应 † |
| 3 | `pipeline_stage` | `string` | — | 所处流水线阶段 † |

## `msgs/moveit_msgs/place_location.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-placelocation)=
### PlaceLocation

完整名 `automsgs.msgs.moveit_msgs.PlaceLocation`；定义于 `msgs/moveit_msgs/place_location.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 放置标识 † |
| 2 | `post_place_posture` | [`automsgs.msgs.trajectory_msgs.JointTrajectory`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectory) | — | 放置后手爪姿态 † |
| 3 | `place_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 放置位姿 † |
| 4 | `quality` | `double` | — | 质量评分 † |
| 5 | `pre_place_approach` | [`GripperTranslation`](manipulation.md#msg-automsgs-msgs-moveit-msgs-grippertranslation) | — | 放置前接近运动 † |
| 6 | `post_place_retreat` | [`GripperTranslation`](manipulation.md#msg-automsgs-msgs-moveit-msgs-grippertranslation) | — | 放置后退避运动 † |
| 7 | `allowed_touch_objects` | `string` | repeated | 允许接触的物体 † |

## `msgs/moveit_msgs/planner_interface_description.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-plannerinterfacedescription)=
### PlannerInterfaceDescription

完整名 `automsgs.msgs.moveit_msgs.PlannerInterfaceDescription`；定义于 `msgs/moveit_msgs/planner_interface_description.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 规划器名 † |
| 2 | `pipeline_id` | `string` | — | 所属流水线 † |
| 3 | `planner_ids` | `string` | repeated | 该流水线下的规划器 id † |

## `msgs/moveit_msgs/planner_params.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-plannerparams)=
### PlannerParams

完整名 `automsgs.msgs.moveit_msgs.PlannerParams`；定义于 `msgs/moveit_msgs/planner_params.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `keys` | `string` | repeated | 参数名 † |
| 2 | `values` | `string` | repeated | 参数值，统一字符串 † |
| 3 | `descriptions` | `string` | repeated | 参数说明 † |

## `msgs/moveit_msgs/planning_options.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-planningoptions)=
### PlanningOptions

完整名 `automsgs.msgs.moveit_msgs.PlanningOptions`；定义于 `msgs/moveit_msgs/planning_options.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `planning_scene_diff` | [`PlanningScene`](manipulation.md#msg-automsgs-msgs-moveit-msgs-planningscene) | — | 规划场景增量 † |
| 2 | `plan_only` | `bool` | — | 只规划不执行 † |
| 3 | `look_around` | `bool` | — | 失败后是否环视 † |
| 4 | `look_around_attempts` | `int32` | — | 环视次数 † |
| 5 | `max_safe_execution_cost` | `double` | — | 允许执行的最大代价 † |
| 6 | `replan` | `bool` | — | 失败后是否重规划 † |
| 7 | `replan_attempts` | `int32` | — | 重规划次数 † |
| 8 | `replan_delay` | `double` | — | 重规划间隔，秒 † |

## `msgs/moveit_msgs/planning_scene.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-planningscene)=
### PlanningScene

完整名 `automsgs.msgs.moveit_msgs.PlanningScene`；定义于 `msgs/moveit_msgs/planning_scene.proto:30`。

Planning scene. Fields 1-7 keep the existing automsgs layout; 8+ match ROS extras.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 场景名 † |
| 2 | `robot_state` | [`automsgs.msgs.sensor_msgs.JointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-jointstate) | — | 机器人关节状态 † |
| 3 | `robot_model_name` | `string` | — | 机器人模型名 † |
| 4 | `allowed_collision_matrix` | [`AllowedCollisionMatrix`](manipulation.md#msg-automsgs-msgs-moveit-msgs-allowedcollisionmatrix) | — | 允许碰撞矩阵 † |
| 5 | `world` | [`PlanningSceneWorld`](manipulation.md#msg-automsgs-msgs-moveit-msgs-planningsceneworld) | — | 世界中的碰撞对象 † |
| 6 | `is_diff` | `bool` | — | 是否为增量 † |
| 7 | `attached_collision_objects` | [`AttachedCollisionObject`](manipulation.md#msg-automsgs-msgs-moveit-msgs-attachedcollisionobject) | repeated | 附着的碰撞对象 † |
| 8 | `full_robot_state` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 完整机器人状态 † |
| 9 | `fixed_frame_transforms` | [`automsgs.msgs.geometry_msgs.TransformStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-transformstamped) | repeated | 固定坐标系变换 † |
| 10 | `link_padding` | [`LinkPadding`](manipulation.md#msg-automsgs-msgs-moveit-msgs-linkpadding) | repeated | 连杆外扩 † |
| 11 | `link_scale` | [`LinkScale`](manipulation.md#msg-automsgs-msgs-moveit-msgs-linkscale) | repeated | 连杆缩放 † |
| 12 | `object_colors` | [`ObjectColor`](manipulation.md#msg-automsgs-msgs-moveit-msgs-objectcolor) | repeated | 对象颜色 † |

## `msgs/moveit_msgs/planning_scene_components.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-planningscenecomponents)=
### PlanningSceneComponents

完整名 `automsgs.msgs.moveit_msgs.PlanningSceneComponents`；定义于 `msgs/moveit_msgs/planning_scene_components.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `components` | `uint32` | — | 组件位掩码，按位取需要的部分 † |

(msg-automsgs-msgs-moveit-msgs-planningscenecomponents-component)=
### 枚举 Component

完整名 `automsgs.msgs.moveit_msgs.PlanningSceneComponents.Component`；定义于 `msgs/moveit_msgs/planning_scene_components.proto:21`。

| 值 | 数值 |
|---|---|
| `COMPONENT_UNSPECIFIED` | 0 |
| `SCENE_SETTINGS` | 1 |
| `ROBOT_STATE` | 2 |
| `ROBOT_STATE_ATTACHED_OBJECTS` | 4 |
| `WORLD_OBJECT_NAMES` | 8 |
| `WORLD_OBJECT_GEOMETRY` | 16 |
| `OCTOMAP` | 32 |
| `TRANSFORMS` | 64 |
| `ALLOWED_COLLISION_MATRIX` | 128 |
| `LINK_PADDING_AND_SCALING` | 256 |
| `OBJECT_COLORS` | 512 |

## `msgs/moveit_msgs/planning_scene_world.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-planningsceneworld)=
### PlanningSceneWorld

完整名 `automsgs.msgs.moveit_msgs.PlanningSceneWorld`；定义于 `msgs/moveit_msgs/planning_scene_world.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `collision_objects` | [`CollisionObject`](manipulation.md#msg-automsgs-msgs-moveit-msgs-collisionobject) | repeated | 碰撞对象列表 † |
| 2 | `octomap` | [`automsgs.msgs.map_msgs.OctomapWithPose`](map.md#msg-automsgs-msgs-map-msgs-octomapwithpose) | — | 八叉树地图及其位姿 † |

## `msgs/moveit_msgs/position_constraint.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-positionconstraint)=
### PositionConstraint

完整名 `automsgs.msgs.moveit_msgs.PositionConstraint`；定义于 `msgs/moveit_msgs/position_constraint.proto:27`。

Position constraint. Fields 1-4 keep the existing automsgs layout used by constraint_samplers; 5+ match ROS PositionConstraint extras.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `link_name` | `string` | — | 受约束连杆 † |
| 2 | `target` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 参考位姿 † |
| 3 | `tolerance` | `double` | — | 默认容差 † |
| 4 | `weight` | `double` | — | 权重 † |
| 5 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 6 | `target_point_offset` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 目标点偏移 † |
| 7 | `constraint_region` | [`BoundingVolume`](manipulation.md#msg-automsgs-msgs-moveit-msgs-boundingvolume) | — | 允许区域 † |

## `msgs/moveit_msgs/position_ik_request.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-positionikrequest)=
### PositionIKRequest

完整名 `automsgs.msgs.moveit_msgs.PositionIKRequest`；定义于 `msgs/moveit_msgs/position_ik_request.proto:24`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `group_name` | `string` | — | 规划组 † |
| 2 | `robot_state` | [`RobotState`](manipulation.md#msg-automsgs-msgs-moveit-msgs-robotstate) | — | 机器人状态 † |
| 3 | `constraints` | [`Constraints`](manipulation.md#msg-automsgs-msgs-moveit-msgs-constraints) | — | 约束集 † |
| 4 | `avoid_collisions` | `bool` | — | 是否避碰 † |
| 5 | `ik_link_name` | `string` | — | 求解逆解的连杆 † |
| 6 | `pose_stamped` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标位姿 † |
| 7 | `ik_link_names` | `string` | repeated | 多末端连杆名 † |
| 8 | `pose_stamped_vector` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | 多末端目标位姿 † |
| 9 | `timeout` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 求解超时 † |

## `msgs/moveit_msgs/robot_model.proto`

包：`automsgs.msgs.moveit_msgs`。0 个消息、0 个枚举。

## `msgs/moveit_msgs/robot_state.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-robotstate)=
### RobotState

完整名 `automsgs.msgs.moveit_msgs.RobotState`；定义于 `msgs/moveit_msgs/robot_state.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `joint_state` | [`automsgs.msgs.sensor_msgs.JointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-jointstate) | — | 关节状态 † |
| 2 | `multi_dof_joint_state` | [`automsgs.msgs.sensor_msgs.MultiDOFJointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-multidofjointstate) | — | 多自由度关节状态 † |
| 3 | `attached_collision_objects` | [`AttachedCollisionObject`](manipulation.md#msg-automsgs-msgs-moveit-msgs-attachedcollisionobject) | repeated | 附着的碰撞对象 † |
| 4 | `is_diff` | `bool` | — | 是否为增量 † |

## `msgs/moveit_msgs/robot_trajectory.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-robottrajectory)=
### RobotTrajectory

完整名 `automsgs.msgs.moveit_msgs.RobotTrajectory`；定义于 `msgs/moveit_msgs/robot_trajectory.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `joint_trajectory` | [`automsgs.msgs.trajectory_msgs.JointTrajectory`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectory) | — | 关节空间轨迹 † |

## `msgs/moveit_msgs/servo_status.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-servostatus)=
### ServoStatus

完整名 `automsgs.msgs.moveit_msgs.ServoStatus`；定义于 `msgs/moveit_msgs/servo_status.proto:20`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `code` | `Code` | — | 状态码枚举 † |
| 2 | `message` | `string` | — | 说明 † |

(msg-automsgs-msgs-moveit-msgs-servostatus-code)=
### 枚举 Code

完整名 `automsgs.msgs.moveit_msgs.ServoStatus.Code`；定义于 `msgs/moveit_msgs/servo_status.proto:21`。

| 值 | 数值 |
|---|---|
| `INVALID` | -1 |
| `NO_WARNING` | 0 |
| `DECELERATE_FOR_APPROACHING_SINGULARITY` | 1 |
| `HALT_FOR_SINGULARITY` | 2 |
| `DECELERATE_FOR_LEAVING_SINGULARITY` | 3 |
| `DECELERATE_FOR_COLLISION` | 4 |
| `HALT_FOR_COLLISION` | 5 |
| `JOINT_BOUND` | 6 |

## `msgs/moveit_msgs/srdf_end_effector.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-srdfendeffector)=
### SrdfEndEffector

完整名 `automsgs.msgs.moveit_msgs.SrdfEndEffector`；定义于 `msgs/moveit_msgs/srdf_end_effector.proto:21`。

SRDF <end_effector> entry.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 末端执行器名 † |
| 2 | `group` | `string` | — | 所属规划组 † |
| 3 | `parent_link` | `string` | — | 父连杆 † |
| 4 | `parent_group` | `string` | — | 父规划组 † |

## `msgs/moveit_msgs/trajectory_constraints.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-trajectoryconstraints)=
### TrajectoryConstraints

完整名 `automsgs.msgs.moveit_msgs.TrajectoryConstraints`；定义于 `msgs/moveit_msgs/trajectory_constraints.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `constraints` | [`Constraints`](manipulation.md#msg-automsgs-msgs-moveit-msgs-constraints) | repeated | 约束集列表，逐点生效 † |

## `msgs/moveit_msgs/visibility_constraint.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-moveit-msgs-visibilityconstraint)=
### VisibilityConstraint

完整名 `automsgs.msgs.moveit_msgs.VisibilityConstraint`；定义于 `msgs/moveit_msgs/visibility_constraint.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `target_radius` | `double` | — | 目标半径，米 † |
| 2 | `target_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 目标位姿 † |
| 3 | `cone_sides` | `int32` | — | 视锥边数 † |
| 4 | `sensor_pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 传感器位姿 † |
| 5 | `max_view_angle` | `double` | — | 最大视角，弧度 † |
| 6 | `max_range_angle` | `double` | — | 最大视距角，弧度 † |
| 7 | `sensor_view_direction` | [`SensorViewDirection`](manipulation.md#msg-automsgs-msgs-moveit-msgs-visibilityconstraint-sensorviewdirection) | — | 传感器朝向枚举 † |
| 8 | `weight` | `double` | — | 权重 † |

(msg-automsgs-msgs-moveit-msgs-visibilityconstraint-sensorviewdirection)=
### 枚举 SensorViewDirection

完整名 `automsgs.msgs.moveit_msgs.VisibilityConstraint.SensorViewDirection`；定义于 `msgs/moveit_msgs/visibility_constraint.proto:22`。

| 值 | 数值 |
|---|---|
| `SENSOR_Z` | 0 |
| `SENSOR_Y` | 1 |
| `SENSOR_X` | 2 |

## `msgs/moveit_msgs/workspace_parameters.proto`

包：`automsgs.msgs.moveit_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-moveit-msgs-workspaceparameters)=
### WorkspaceParameters

完整名 `automsgs.msgs.moveit_msgs.WorkspaceParameters`；定义于 `msgs/moveit_msgs/workspace_parameters.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `min_corner` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 工作空间最小角 † |
| 3 | `max_corner` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 工作空间最大角 † |

## 小结

本页共 53 个消息、7 个枚举（65 个枚举值）、261 个字段；11 个字段在 proto 里有注释，另有 250 个字段的说明来自 notes 登记，合计 261 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
