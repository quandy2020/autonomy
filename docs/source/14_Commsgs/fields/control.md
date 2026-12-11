# 控制与载具

覆盖 33 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/control_msgs/admittance_controller_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-admittancecontrollerstate)=
### AdmittanceControllerState

完整名 `automsgs.msgs.control_msgs.AdmittanceControllerState`；定义于 `msgs/control_msgs/admittance_controller_state.proto:29`。

Admittance controller parameters and cartesian/joint state.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `mass` | [`automsgs.msgs.std_msgs.Float64MultiArray`](basic.md#msg-automsgs-msgs-std-msgs-float64multiarray) | — | 6-vector of mass terms used in the admittance calculation. |
| 2 | `damping` | [`automsgs.msgs.std_msgs.Float64MultiArray`](basic.md#msg-automsgs-msgs-std-msgs-float64multiarray) | — | 6-vector of damping terms used in the admittance calculation. |
| 3 | `stiffness` | [`automsgs.msgs.std_msgs.Float64MultiArray`](basic.md#msg-automsgs-msgs-std-msgs-float64multiarray) | — | 6-vector of stiffness terms used in the admittance calculation. |
| 4 | `rot_base_control` | [`automsgs.msgs.geometry_msgs.Quaternion`](geometry.md#msg-automsgs-msgs-geometry-msgs-quaternion) | — | Orientation of the control frame. |
| 5 | `ref_trans_base_ft` | [`automsgs.msgs.geometry_msgs.TransformStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-transformstamped) | — | Force-torque sensor transform at the reference joint configuration. |
| 6 | `selected_axes` | [`automsgs.msgs.std_msgs.Int8MultiArray`](basic.md#msg-automsgs-msgs-std-msgs-int8multiarray) | — | 6-vector of 0/1 describing if admittance is enabled in the corresponding control-frame axis. |
| 7 | `ft_sensor_frame` | [`automsgs.msgs.std_msgs.String`](basic.md#msg-automsgs-msgs-std-msgs-string) | — | Name of the force-torque frame. |
| 8 | `admittance_position` | [`automsgs.msgs.geometry_msgs.TransformStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-transformstamped) | — | 导纳控制修正后的位姿 † |
| 9 | `admittance_acceleration` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 导纳项加速度 † |
| 10 | `admittance_velocity` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 导纳项速度 † |
| 11 | `wrench_base` | [`automsgs.msgs.geometry_msgs.WrenchStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-wrenchstamped) | — | 机座受力 † |
| 12 | `joint_state` | [`automsgs.msgs.sensor_msgs.JointState`](sensor.md#msg-automsgs-msgs-sensor-msgs-jointstate) | — | 关节状态 † |

## `msgs/control_msgs/battery_state_array.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-batterystatearray)=
### BatteryStateArray

完整名 `automsgs.msgs.control_msgs.BatteryStateArray`；定义于 `msgs/control_msgs/battery_state_array.proto:22`。

Publishes values for multiple batteries at once.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `battery_states` | [`automsgs.msgs.sensor_msgs.BatteryState`](sensor.md#msg-automsgs-msgs-sensor-msgs-batterystate) | repeated | 电池遥测列表 † |

## `msgs/control_msgs/dynamic_interface_group_values.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-dynamicinterfacegroupvalues)=
### DynamicInterfaceGroupValues

完整名 `automsgs.msgs.control_msgs.DynamicInterfaceGroupValues`；定义于 `msgs/control_msgs/dynamic_interface_group_values.proto:23`。

Interface values grouped by named interface groups (e.g. flange analog IOs).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `interface_groups` | `string` | repeated | Interface group names, e.g. ["flange_analog_IOs", "flange_vacuum"]. |
| 3 | `interface_values` | [`InterfaceValue`](control.md#msg-automsgs-msgs-control-msgs-interfacevalue) | repeated | Key-value pairs for each group listed in `interface_groups`. |

## `msgs/control_msgs/dynamic_interface_values.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-dynamicinterfacevalues)=
### DynamicInterfaceValues

完整名 `automsgs.msgs.control_msgs.DynamicInterfaceValues`；定义于 `msgs/control_msgs/dynamic_interface_values.proto:23`。

Dynamic interface state and command values.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `states` | [`InterfaceValue`](control.md#msg-automsgs-msgs-control-msgs-interfacevalue) | — | 各接口当前值 † |
| 3 | `commands` | [`InterfaceValue`](control.md#msg-automsgs-msgs-control-msgs-interfacevalue) | — | 各接口目标值 † |

## `msgs/control_msgs/dynamic_joint_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-dynamicjointstate)=
### DynamicJointState

完整名 `automsgs.msgs.control_msgs.DynamicJointState`；定义于 `msgs/control_msgs/dynamic_joint_state.proto:23`。

Per-joint interface names and values (dynamic joint state).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `joint_names` | `string` | repeated | Resource names, e.g. ["arm_joint_1", "arm_joint_2", "gripper_joint"]. |
| 3 | `interface_values` | [`InterfaceValue`](control.md#msg-automsgs-msgs-control-msgs-interfacevalue) | repeated | Interfaces and values for each joint listed in `joint_names`. |

## `msgs/control_msgs/float64_values.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-float64values)=
### Float64Values

完整名 `automsgs.msgs.control_msgs.Float64Values`；定义于 `msgs/control_msgs/float64_values.proto:23`。

Values corresponding to the interfaces or joints defined in Keys. Size and order must match Keys.keys.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `values` | `double` | repeated | 数值数组 † |

## `msgs/control_msgs/gripper_command.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-grippercommand)=
### GripperCommand

完整名 `automsgs.msgs.control_msgs.GripperCommand`；定义于 `msgs/control_msgs/gripper_command.proto:20`。

Command for a single-DOF gripper (gap + max effort).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `position` | `double` | — | 目标开口 † |
| 2 | `max_effort` | `double` | — | 最大夹持力 † |

## `msgs/control_msgs/interface_value.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-interfacevalue)=
### InterfaceValue

完整名 `automsgs.msgs.control_msgs.InterfaceValue`；定义于 `msgs/control_msgs/interface_value.proto:20`。

Resource interface names paired with corresponding values.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `interface_names` | `string` | repeated | 接口名列表 † |
| 2 | `values` | `double` | repeated | 与接口名对齐的值 † |

## `msgs/control_msgs/joint_command.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-jointcommand)=
### JointCommand

完整名 `automsgs.msgs.control_msgs.JointCommand`；定义于 `msgs/control_msgs/joint_command.proto:22`。

Command for a specific interface across multiple joints.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `joint_names` | `string` | repeated | 关节名列表 † |
| 3 | `interface_name` | `string` | — | Interface type to command (e.g. "position", "velocity", "effort"). |
| 4 | `values` | `double` | repeated | Length must match `joint_names`. |

## `msgs/control_msgs/joint_component_tolerance.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-control-msgs-jointcomponenttolerance)=
### JointComponentTolerance

完整名 `automsgs.msgs.control_msgs.JointComponentTolerance`；定义于 `msgs/control_msgs/joint_component_tolerance.proto:22`。

JointTolerance variant with a component selector for multi-DOF joints. X/Y/Z_AXIS apply to a single axis; TRANSLATION is Euclidean distance (m); ROTATION is quaternion difference (rad). Z_AXIS is only valid with a floating joint.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `joint_name` | `string` | — | 关节名 † |
| 2 | `component` | `Component` | — | 分量枚举 † |
| 3 | `position` | `double` | — | 位置容差 † |
| 4 | `velocity` | `double` | — | 速度容差 † |
| 5 | `acceleration` | `double` | — | 加速度容差 † |

(msg-automsgs-msgs-control-msgs-jointcomponenttolerance-component)=
### 枚举 Component

完整名 `automsgs.msgs.control_msgs.JointComponentTolerance.Component`；定义于 `msgs/control_msgs/joint_component_tolerance.proto:23`。

| 值 | 数值 |
|---|---|
| `COMPONENT_UNSPECIFIED` | 0 |
| `X_AXIS` | 1 |
| `Y_AXIS` | 2 |
| `Z_AXIS` | 3 |
| `TRANSLATION` | 4 |
| `ROTATION` | 5 |

## `msgs/control_msgs/joint_controller_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-jointcontrollerstate)=
### JointControllerState

完整名 `automsgs.msgs.control_msgs.JointControllerState`；定义于 `msgs/control_msgs/joint_controller_state.proto:23`。

Current controller state of one joint. Deprecated as of Humble in favor of SingleDOFStateStamped.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `set_point` | `double` | — | 设定值 † |
| 3 | `process_value` | `double` | — | 实测值 † |
| 4 | `process_value_dot` | `double` | — | 实测变化率 † |
| 5 | `error` | `double` | — | 误差 † |
| 6 | `time_step` | `double` | — | 控制周期，秒 † |
| 7 | `command` | `double` | — | 控制输出 † |
| 8 | `p` | `double` | — | 比例增益 † |
| 9 | `i` | `double` | — | 积分增益 † |
| 10 | `d` | `double` | — | 微分增益 † |
| 11 | `i_clamp` | `double` | — | 积分限幅 † |
| 12 | `antiwindup` | `bool` | — | 是否启用抗积分饱和 † |

## `msgs/control_msgs/joint_jog.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-jointjog)=
### JointJog

完整名 `automsgs.msgs.control_msgs.JointJog`；定义于 `msgs/control_msgs/joint_jog.proto:22`。

Instantaneous joint-velocity jog command (ROS control_msgs/JointJog analogue).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `frame_id` | `string` | — | Optional frame for interpreting displacements / velocities. |
| 3 | `joint_names` | `string` | repeated | 关节名列表 † |
| 4 | `displacements` | `double` | repeated | 位移增量 † |
| 5 | `velocities` | `double` | repeated | 速度 † |
| 6 | `duration` | `double` | — | 持续时间，秒 † |

## `msgs/control_msgs/joint_tolerance.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-jointtolerance)=
### JointTolerance

完整名 `automsgs.msgs.control_msgs.JointTolerance`；定义于 `msgs/control_msgs/joint_tolerance.proto:22`。

Allowed deviation from setpoints. Special values: 0  - unspecified, keep the default -1  - erased, unrestricted motion

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 关节名 † |
| 2 | `position` | `double` | — | Radians or meters. |
| 3 | `velocity` | `double` | — | rad/s or m/s. |
| 4 | `acceleration` | `double` | — | rad/s^2 or m/s^2. |

## `msgs/control_msgs/joint_trajectory_controller_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-jointtrajectorycontrollerstate)=
### JointTrajectoryControllerState

完整名 `automsgs.msgs.control_msgs.JointTrajectoryControllerState`；定义于 `msgs/control_msgs/joint_trajectory_controller_state.proto:24`。

Current state of a JointTrajectoryController.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `joint_names` | `string` | repeated | 关节名列表 † |
| 3 | `reference` | [`automsgs.msgs.trajectory_msgs.JointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectorypoint) | — | 参考轨迹点 † |
| 4 | `feedback` | [`automsgs.msgs.trajectory_msgs.JointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectorypoint) | — | 实测轨迹点 † |
| 5 | `error` | [`automsgs.msgs.trajectory_msgs.JointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectorypoint) | — | 误差轨迹点 † |
| 6 | `output` | [`automsgs.msgs.trajectory_msgs.JointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-jointtrajectorypoint) | — | 控制输出轨迹点 † |
| 7 | `multi_dof_joint_names` | `string` | repeated | 多自由度关节名 † |
| 8 | `multi_dof_reference` | [`automsgs.msgs.trajectory_msgs.MultiDOFJointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectorypoint) | — | 多自由度参考 † |
| 9 | `multi_dof_feedback` | [`automsgs.msgs.trajectory_msgs.MultiDOFJointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectorypoint) | — | 多自由度实测 † |
| 10 | `multi_dof_error` | [`automsgs.msgs.trajectory_msgs.MultiDOFJointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectorypoint) | — | 多自由度误差 † |
| 11 | `multi_dof_output` | [`automsgs.msgs.trajectory_msgs.MultiDOFJointTrajectoryPoint`](geometry.md#msg-automsgs-msgs-trajectory-msgs-multidofjointtrajectorypoint) | — | 多自由度输出 † |
| 12 | `speed_scaling_factor` | `double` | — | Speed scaling factor currently applied to trajectory execution. |

## `msgs/control_msgs/keys.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-keys)=
### Keys

完整名 `automsgs.msgs.control_msgs.Keys`；定义于 `msgs/control_msgs/keys.proto:22`。

List of names defining interfaces, joints, or other string-based entities.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `keys` | `string` | repeated | 按键列表 † |

## `msgs/control_msgs/mecanum_drive_controller_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-mecanumdrivecontrollerstate)=
### MecanumDriveControllerState

完整名 `automsgs.msgs.control_msgs.MecanumDriveControllerState`；定义于 `msgs/control_msgs/mecanum_drive_controller_state.proto:23`。

State of a mecanum-drive controller.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `front_left_wheel_velocity` | `double` | — | 左前轮速 † |
| 3 | `back_left_wheel_velocity` | `double` | — | 左后轮速 † |
| 4 | `back_right_wheel_velocity` | `double` | — | 右后轮速 † |
| 5 | `front_right_wheel_velocity` | `double` | — | 右前轮速 † |
| 6 | `reference_velocity` | [`automsgs.msgs.geometry_msgs.Twist`](geometry.md#msg-automsgs-msgs-geometry-msgs-twist) | — | 参考速度 † |

## `msgs/control_msgs/motion_argument.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-motionargument)=
### MotionArgument

完整名 `automsgs.msgs.control_msgs.MotionArgument`；定义于 `msgs/control_msgs/motion_argument.proto:20`。

Key-value pair used as a vendor/use-case specific MotionPrimitive argument.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 参数名 † |
| 2 | `value` | `double` | — | 参数值 † |

## `msgs/control_msgs/motion_primitive.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-control-msgs-motionprimitive)=
### MotionPrimitive

完整名 `automsgs.msgs.control_msgs.MotionPrimitive`；定义于 `msgs/control_msgs/motion_primitive.proto:25`。

One motion primitive (PTP / LIN / CIRC, plus vendor-specific arguments). ROS int8 constants: UNKNOWN=-1, LINEAR_JOINT=0, LINEAR_CARTESIAN=50, CIRCULAR_CARTESIAN=51. Proto3 default of `type` is LINEAR_JOINT (0); use UNKNOWN for an unset primitive.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `type` | `Type` | — | 运动类型枚举 † |
| 2 | `blend_radius` | `double` | — | 与下一段的过渡半径，米 † |
| 3 | `additional_arguments` | [`MotionArgument`](control.md#msg-automsgs-msgs-control-msgs-motionargument) | repeated | Vendor-specific arguments, e.g. (max) velocity / acceleration / efficiency. |
| 4 | `poses` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | Cartesian targets; circular motions may include via + goal. |
| 5 | `joint_positions` | `double` | repeated | 目标关节角，弧度 † |

(msg-automsgs-msgs-control-msgs-motionprimitive-type)=
### 枚举 Type

完整名 `automsgs.msgs.control_msgs.MotionPrimitive.Type`；定义于 `msgs/control_msgs/motion_primitive.proto:26`。

| 值 | 数值 | 说明 |
|---|---|---|
| `UNKNOWN` | -1 | — |
| `LINEAR_JOINT` | 0 | Often referred as PTP |
| `LINEAR_CARTESIAN` | 50 | Often referred as LIN |
| `CIRCULAR_CARTESIAN` | 51 | Often referred as CIRC |

## `msgs/control_msgs/motion_primitive_sequence.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-motionprimitivesequence)=
### MotionPrimitiveSequence

完整名 `automsgs.msgs.control_msgs.MotionPrimitiveSequence`；定义于 `msgs/control_msgs/motion_primitive_sequence.proto:22`。

Ordered list of motion primitives executed in sequence.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `motions` | [`MotionPrimitive`](control.md#msg-automsgs-msgs-control-msgs-motionprimitive) | repeated | 运动段列表 † |

## `msgs/control_msgs/multi_dof_command.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-multidofcommand)=
### MultiDOFCommand

完整名 `automsgs.msgs.control_msgs.MultiDOFCommand`；定义于 `msgs/control_msgs/multi_dof_command.proto:20`。

Command for multiple degrees of freedom (joints, Cartesian axes, GPIO, ...).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `dof_names` | `string` | repeated | 自由度名列表 † |
| 2 | `values` | `double` | repeated | 与名字对齐的目标值 † |
| 3 | `values_dot` | `double` | repeated | First derivative of `values`, e.g. velocity if values are positions. |

## `msgs/control_msgs/multi_dof_state_stamped.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-multidofstatestamped)=
### MultiDOFStateStamped

完整名 `automsgs.msgs.control_msgs.MultiDOFStateStamped`；定义于 `msgs/control_msgs/multi_dof_state_stamped.proto:23`。

Current controller state of multiple degrees of freedom.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `dof_states` | [`SingleDOFState`](control.md#msg-automsgs-msgs-control-msgs-singledofstate) | repeated | 各自由度状态 † |

## `msgs/control_msgs/pid_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-pidstate)=
### PidState

完整名 `automsgs.msgs.control_msgs.PidState`；定义于 `msgs/control_msgs/pid_state.proto:23`。

PID controller internal state.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `timestep` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 采样周期 † |
| 3 | `error` | `double` | — | error = target - state |
| 4 | `error_dot` | `double` | — | 误差变化率 † |
| 5 | `p_error` | `double` | — | 比例项误差 † |
| 6 | `i_error` | `double` | — | 积分项误差 † |
| 7 | `d_error` | `double` | — | 微分项误差 † |
| 8 | `p_term` | `double` | — | 比例输出 † |
| 9 | `i_term` | `double` | — | 积分输出 † |
| 10 | `d_term` | `double` | — | 微分输出 † |
| 11 | `i_max` | `double` | — | 积分上限 † |
| 12 | `i_min` | `double` | — | 积分下限 † |
| 13 | `output` | `double` | — | 总输出 † |

## `msgs/control_msgs/single_dof_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-singledofstate)=
### SingleDOFState

完整名 `automsgs.msgs.control_msgs.SingleDOFState`；定义于 `msgs/control_msgs/single_dof_state.proto:20`。

Current controller state of one degree of freedom.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | DoF name, e.g. joint or Cartesian axis name. |
| 2 | `reference` | `double` | — | 参考值 † |
| 3 | `feedback` | `double` | — | 实测值 † |
| 4 | `feedback_dot` | `double` | — | 实测变化率 † |
| 5 | `error` | `double` | — | 误差 † |
| 6 | `error_dot` | `double` | — | 误差变化率 † |
| 7 | `time_step` | `double` | — | 控制周期，秒 † |
| 8 | `output` | `double` | — | 控制输出 † |

## `msgs/control_msgs/single_dof_state_stamped.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-singledofstatestamped)=
### SingleDOFStateStamped

完整名 `automsgs.msgs.control_msgs.SingleDOFStateStamped`；定义于 `msgs/control_msgs/single_dof_state_stamped.proto:23`。

Stamped controller state of one degree of freedom.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `dof_state` | [`SingleDOFState`](control.md#msg-automsgs-msgs-control-msgs-singledofstate) | — | 单自由度状态 † |

## `msgs/control_msgs/speed_scaling_factor.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-speedscalingfactor)=
### SpeedScalingFactor

完整名 `automsgs.msgs.control_msgs.SpeedScalingFactor`；定义于 `msgs/control_msgs/speed_scaling_factor.proto:21`。

Scaling factor for trajectory execution. 1.0 is normal speed, 0.0 is a full pause. Negative values are not allowed.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `factor` | `double` | — | 速度缩放系数，0 到 1 † |

## `msgs/control_msgs/steering_controller_status.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-steeringcontrollerstatus)=
### SteeringControllerStatus

完整名 `automsgs.msgs.control_msgs.SteeringControllerStatus`；定义于 `msgs/control_msgs/steering_controller_status.proto:22`。

Steering-controller feedback: traction / steer joint states and commands.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `traction_wheels_position` | `double` | repeated | Positions of traction wheels if the robot is position-controlled. |
| 3 | `traction_wheels_velocity` | `double` | repeated | Velocities of traction wheels if the robot is velocity-controlled. |
| 4 | `steer_positions` | `double` | repeated | 各转向轮位置 † |
| 5 | `linear_velocity_command` | `double` | repeated | 线速度指令 † |
| 6 | `steering_angle_command` | `double` | repeated | 转向角指令 † |

## `msgs/control_msgs/vda5050_safety_state.proto`

包：`automsgs.msgs.control_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-control-msgs-vda5050safetystate)=
### VDA5050SafetyState

完整名 `automsgs.msgs.control_msgs.VDA5050SafetyState`；定义于 `msgs/control_msgs/vda5050_safety_state.proto:21`。

VDA5050 safety state (e-stop acknowledge type + protective field). e_stop values: "autoAck", "manual", "remote", "none".

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `e_stop` | `string` | — | Acknowledge type of e-stop: autoAck / manual / remote / none. |
| 2 | `field_violation` | `bool` | — | True if a protective field is violated. |

## `msgs/vehicle_msgs/event_severity.proto`

包：`automsgs.msgs.vehicle_msgs`。0 个消息、1 个枚举。

(msg-automsgs-msgs-vehicle-msgs-eventseverity)=
### 枚举 EventSeverity

完整名 `automsgs.msgs.vehicle_msgs.EventSeverity`；定义于 `msgs/vehicle_msgs/event_severity.proto:19`。

| 值 | 数值 |
|---|---|
| `EVENT_SEVERITY_INFO` | 0 |
| `EVENT_SEVERITY_WARNING` | 1 |
| `EVENT_SEVERITY_ERROR` | 2 |

## `msgs/vehicle_msgs/robot_event.proto`

包：`automsgs.msgs.vehicle_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vehicle-msgs-robotevent)=
### RobotEvent

完整名 `automsgs.msgs.vehicle_msgs.RobotEvent`；定义于 `msgs/vehicle_msgs/robot_event.proto:26`。

事件推送（ReceiveBotEvents）

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `timestamp` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 事件时间 † |
| 2 | `type` | [`RobotEventType`](control.md#msg-automsgs-msgs-vehicle-msgs-roboteventtype) | — | 事件类型枚举 † |
| 3 | `severity` | [`EventSeverity`](control.md#msg-automsgs-msgs-vehicle-msgs-eventseverity) | — | 严重级别 † |
| 4 | `task_type` | [`RobotTaskType`](control.md#msg-automsgs-msgs-vehicle-msgs-robottasktype) | — | 相关任务类型 † |
| 5 | `cmd_id` | `string` | — | 相关指令标识 † |
| 6 | `message` | `string` | — | 事件说明 † |
| 7 | `error_code` | [`automsgs.msgs.status_msgs.StatusCode`](vision.md#msg-automsgs-msgs-status-msgs-statuscode) | — | 错误码 † |

## `msgs/vehicle_msgs/robot_event_type.proto`

包：`automsgs.msgs.vehicle_msgs`。0 个消息、1 个枚举。

(msg-automsgs-msgs-vehicle-msgs-roboteventtype)=
### 枚举 RobotEventType

完整名 `automsgs.msgs.vehicle_msgs.RobotEventType`；定义于 `msgs/vehicle_msgs/robot_event_type.proto:19`。

| 值 | 数值 |
|---|---|
| `ROBOT_EVENT_UNKNOWN` | 0 |
| `ROBOT_EVENT_TASK_STARTED` | 1 |
| `ROBOT_EVENT_TASK_COMPLETED` | 2 |
| `ROBOT_EVENT_TASK_FAILED` | 3 |
| `ROBOT_EVENT_TASK_CANCELED` | 4 |
| `ROBOT_EVENT_FAULT` | 5 |
| `ROBOT_EVENT_BATTERY_LOW` | 6 |
| `ROBOT_EVENT_DOCK_COMPLETED` | 7 |
| `ROBOT_EVENT_MAP_CHANGED` | 8 |
| `ROBOT_EVENT_EMERGENCY_STOP` | 9 |

## `msgs/vehicle_msgs/robot_state.proto`

包：`automsgs.msgs.vehicle_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-vehicle-msgs-robotstate)=
### RobotState

完整名 `automsgs.msgs.vehicle_msgs.RobotState`；定义于 `msgs/vehicle_msgs/robot_state.proto:26`。

周期推送的机器人快照（ReceiveBotStates / GetRobotSnapshot）

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `timestamp` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 状态时间 † |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | — | 当前位姿 † |
| 3 | `twist` | [`automsgs.msgs.geometry_msgs.TwistStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-twiststamped) | — | 当前速度 † |
| 4 | `battery_percent` | `float` | — | 电量百分比 † |
| 5 | `map_name` | `string` | — | 当前地图名 † |
| 6 | `global_frame` | `string` | — | 全局坐标系 † |
| 7 | `active_task_type` | [`RobotTaskType`](control.md#msg-automsgs-msgs-vehicle-msgs-robottasktype) | — | 当前任务类型 † |
| 8 | `active_task_status` | [`RobotTaskStatus`](control.md#msg-automsgs-msgs-vehicle-msgs-robottaskstatus) | — | 当前任务状态 † |
| 9 | `active_cmd_id` | `string` | — | 当前指令标识 † |
| 10 | `motion_enabled` | `bool` | — | 运动是否使能 † |
| 11 | `is_docked` | `bool` | — | 是否已对接充电桩 † |
| 12 | `is_charging` | `bool` | — | 是否正在充电 † |
| 13 | `localization_quality` | `float` | — | [0, 1]，定位质量估计 |

## `msgs/vehicle_msgs/robot_task_status.proto`

包：`automsgs.msgs.vehicle_msgs`。0 个消息、1 个枚举。

(msg-automsgs-msgs-vehicle-msgs-robottaskstatus)=
### 枚举 RobotTaskStatus

完整名 `automsgs.msgs.vehicle_msgs.RobotTaskStatus`；定义于 `msgs/vehicle_msgs/robot_task_status.proto:19`。

| 值 | 数值 |
|---|---|
| `ROBOT_TASK_STATUS_UNKNOWN` | 0 |
| `ROBOT_TASK_STATUS_IDLE` | 1 |
| `ROBOT_TASK_STATUS_RUNNING` | 2 |
| `ROBOT_TASK_STATUS_PAUSED` | 3 |
| `ROBOT_TASK_STATUS_SUCCEEDED` | 4 |
| `ROBOT_TASK_STATUS_FAILED` | 5 |
| `ROBOT_TASK_STATUS_CANCELED` | 6 |

## `msgs/vehicle_msgs/robot_task_type.proto`

包：`automsgs.msgs.vehicle_msgs`。0 个消息、1 个枚举。

(msg-automsgs-msgs-vehicle-msgs-robottasktype)=
### 枚举 RobotTaskType

完整名 `automsgs.msgs.vehicle_msgs.RobotTaskType`；定义于 `msgs/vehicle_msgs/robot_task_type.proto:20`。

与 bridge.proto TaskType 数值对齐，供状态流与 Command RPC 共用

| 值 | 数值 | 说明 |
|---|---|---|
| `ROBOT_TASK_NONE` | 0 | — |
| `ROBOT_TASK_NAVIGATION` | 1 | — |
| `ROBOT_TASK_FOLLOW` | 2 | — |
| `ROBOT_TASK_TELEOP` | 3 | — |
| `ROBOT_TASK_EXPLORATION` | 4 | — |
| `ROBOT_TASK_DOCK` | 5 | — |
| `ROBOT_TASK_MAP` | 6 | — |
| `ROBOT_TASK_MANIPULATION` | 7 | — |
| `ROBOT_TASK_VOICE` | 8 | — |
| `ROBOT_TASK_COVERAGE` | 9 | Complete area coverage navigation |

## 小结

本页共 29 个消息、6 个枚举（40 个枚举值）、144 个字段；28 个字段在 proto 里有注释，另有 116 个字段的说明来自 notes 登记，合计 144 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
