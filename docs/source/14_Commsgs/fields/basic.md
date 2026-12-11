# 基础类型：时间、头、标识与动作状态

覆盖 36 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/action_msgs/goal_info.proto`

包：`automsgs.msgs.action_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-action-msgs-goalinfo)=
### GoalInfo

完整名 `automsgs.msgs.action_msgs.GoalInfo`；定义于 `msgs/action_msgs/goal_info.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_id` | [`automsgs.msgs.unique_identifier_msgs.UUID`](basic.md#msg-automsgs-msgs-unique-identifier-msgs-uuid) | — | Goal ID. |
| 2 | `stamp` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | Time when the goal was accepted. |

## `msgs/action_msgs/goal_status.proto`

包：`automsgs.msgs.action_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-action-msgs-goalstatus)=
### GoalStatus

完整名 `automsgs.msgs.action_msgs.GoalStatus`；定义于 `msgs/action_msgs/goal_status.proto:23`。

Action goal state after acceptance by an action server. See http://design.ros2.org/articles/actions.html

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `goal_info` | [`GoalInfo`](basic.md#msg-automsgs-msgs-action-msgs-goalinfo) | — | Goal info (contains ID and timestamp). |
| 2 | `status` | `Status` | — | Action goal state-machine status. |

(msg-automsgs-msgs-action-msgs-goalstatus-status)=
### 枚举 Status

完整名 `automsgs.msgs.action_msgs.GoalStatus.Status`；定义于 `msgs/action_msgs/goal_status.proto:24`。

| 值 | 数值 |
|---|---|
| `STATUS_UNKNOWN` | 0 |
| `STATUS_ACCEPTED` | 1 |
| `STATUS_EXECUTING` | 2 |
| `STATUS_CANCELING` | 3 |
| `STATUS_SUCCEEDED` | 4 |
| `STATUS_CANCELED` | 5 |
| `STATUS_ABORTED` | 6 |

## `msgs/action_msgs/goal_status_array.proto`

包：`automsgs.msgs.action_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-action-msgs-goalstatusarray)=
### GoalStatusArray

完整名 `automsgs.msgs.action_msgs.GoalStatusArray`；定义于 `msgs/action_msgs/goal_status_array.proto:22`。

An array of goal statuses.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `status_list` | [`GoalStatus`](basic.md#msg-automsgs-msgs-action-msgs-goalstatus) | repeated | 目标状态列表 † |

## `msgs/builtin_interfaces/duration.proto`

包：`automsgs.msgs.builtin_interfaces`。1 个消息、0 个枚举。

(msg-automsgs-msgs-builtin-interfaces-duration)=
### Duration

完整名 `automsgs.msgs.builtin_interfaces.Duration`；定义于 `msgs/builtin_interfaces/duration.proto:21`。

Duration defines a period between two time points. Messages of this datatype follow ROS Duration semantics.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sec` | `int32` | — | The seconds component, valid over all int32 values. |
| 2 | `nanosec` | `int32` | — | The nanoseconds component, valid in the range [0, 1e9), to be added to the seconds component. e.g. The duration -1.7 seconds is represented as {sec: -2, nanosec: 3e8} The duration 1.7 seconds is represented as {sec: 1, nanosec: 7e8} |

## `msgs/builtin_interfaces/time.proto`

包：`automsgs.msgs.builtin_interfaces`。1 个消息、0 个枚举。

(msg-automsgs-msgs-builtin-interfaces-time)=
### Time

完整名 `automsgs.msgs.builtin_interfaces.Time`；定义于 `msgs/builtin_interfaces/time.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `sec` | `int32` | — | The seconds component, valid over all int32 values. |
| 2 | `nanosec` | `uint32` | — | The nanoseconds component, valid in the range [0, 1e9), to be added to the seconds component. e.g. The time -1.7 seconds is represented as {sec: -2, nanosec: 3e8} The time 1.7 seconds is represented as {sec: 1, nanosec: 7e8} |

## `msgs/std_msgs/bool.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-bool)=
### Bool

完整名 `automsgs.msgs.std_msgs.Bool`；定义于 `msgs/std_msgs/bool.proto:24`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `bool` | — | 包装的 bool 值 † |

## `msgs/std_msgs/byte.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-byte)=
### Byte

完整名 `automsgs.msgs.std_msgs.Byte`；定义于 `msgs/std_msgs/byte.proto:25`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `int32` | — | proto3 has no byte; use int32 for -128..127 |

## `msgs/std_msgs/byte_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-bytemultiarray)=
### ByteMultiArray

完整名 `automsgs.msgs.std_msgs.ByteMultiArray`；定义于 `msgs/std_msgs/byte_multi_array.proto:29`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs. Please look at the MultiArrayLayout message definition for documentation on all multiarrays.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | specification of data layout |
| 2 | `data` | `bytes` | — | array of data (single bytes field) |

## `msgs/std_msgs/char.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-char)=
### Char

完整名 `automsgs.msgs.std_msgs.Char`；定义于 `msgs/std_msgs/char.proto:24`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `uint32` | — | proto3 has no char; use uint32 for code point |

## `msgs/std_msgs/color_rgba.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-colorrgba)=
### ColorRGBA

完整名 `automsgs.msgs.std_msgs.ColorRGBA`；定义于 `msgs/std_msgs/color_rgba.proto:19`。

RGBA 颜色，四个分量都归一化到 0 到 1。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `r` | `float` | — | 红色分量，0 到 1 † |
| 2 | `g` | `float` | — | 绿色分量，0 到 1 † |
| 3 | `b` | `float` | — | 蓝色分量，0 到 1 † |
| 4 | `a` | `float` | — | 透明度，0 到 1 † |

## `msgs/std_msgs/empty.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-empty)=
### Empty

完整名 `automsgs.msgs.std_msgs.Empty`；定义于 `msgs/std_msgs/empty.proto:19`。

该消息没有字段。

## `msgs/std_msgs/float32.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-float32)=
### Float32

完整名 `automsgs.msgs.std_msgs.Float32`；定义于 `msgs/std_msgs/float32.proto:24`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `float` | — | 包装的 float 值 † |

## `msgs/std_msgs/float32_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-float32multiarray)=
### Float32MultiArray

完整名 `automsgs.msgs.std_msgs.Float32MultiArray`；定义于 `msgs/std_msgs/float32_multi_array.proto:29`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs. Please look at the MultiArrayLayout message definition for documentation on all multiarrays.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | specification of data layout |
| 2 | `data` | `float` | repeated | array of data |

## `msgs/std_msgs/float64.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-float64)=
### Float64

完整名 `automsgs.msgs.std_msgs.Float64`；定义于 `msgs/std_msgs/float64.proto:24`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `double` | — | 包装的 double 值 † |

## `msgs/std_msgs/float64_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-float64multiarray)=
### Float64MultiArray

完整名 `automsgs.msgs.std_msgs.Float64MultiArray`；定义于 `msgs/std_msgs/float64_multi_array.proto:29`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs. Please look at the MultiArrayLayout message definition for documentation on all multiarrays.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | specification of data layout |
| 2 | `data` | `double` | repeated | array of data |

## `msgs/std_msgs/header.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-header)=
### Header

完整名 `automsgs.msgs.std_msgs.Header`；定义于 `msgs/std_msgs/header.proto:24`。

Standard metadata for higher-level stamped data types. This is generally used to communicate timestamped data in a particular coordinate frame.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `stamp` | [`builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | Two-integer timestamp that is expressed as seconds and nanoseconds. |
| 2 | `frame_id` | `string` | — | Transform frame with which this data is associated. |

## `msgs/std_msgs/int16.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int16)=
### Int16

完整名 `automsgs.msgs.std_msgs.Int16`；定义于 `msgs/std_msgs/int16.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `int32` | — | proto3: use int32 for int16 range |

## `msgs/std_msgs/int16_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int16multiarray)=
### Int16MultiArray

完整名 `automsgs.msgs.std_msgs.Int16MultiArray`；定义于 `msgs/std_msgs/int16_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `int32` | repeated | original int16 |

## `msgs/std_msgs/int32.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int32)=
### Int32

完整名 `automsgs.msgs.std_msgs.Int32`；定义于 `msgs/std_msgs/int32.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `int32` | — | 包装的 int32 值 † |

## `msgs/std_msgs/int32_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int32multiarray)=
### Int32MultiArray

完整名 `automsgs.msgs.std_msgs.Int32MultiArray`；定义于 `msgs/std_msgs/int32_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `int32` | repeated | int32 数组 † |

## `msgs/std_msgs/int64.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int64)=
### Int64

完整名 `automsgs.msgs.std_msgs.Int64`；定义于 `msgs/std_msgs/int64.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `int64` | — | 包装的 int64 值 † |

## `msgs/std_msgs/int64_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int64multiarray)=
### Int64MultiArray

完整名 `automsgs.msgs.std_msgs.Int64MultiArray`；定义于 `msgs/std_msgs/int64_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `int64` | repeated | int64 数组 † |

## `msgs/std_msgs/int8.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int8)=
### Int8

完整名 `automsgs.msgs.std_msgs.Int8`；定义于 `msgs/std_msgs/int8.proto:24`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `int32` | — | proto3: use int32 for int8 range |

## `msgs/std_msgs/int8_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-int8multiarray)=
### Int8MultiArray

完整名 `automsgs.msgs.std_msgs.Int8MultiArray`；定义于 `msgs/std_msgs/int8_multi_array.proto:26`。

This was originally provided as an example message. It is deprecated as of Foxy It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | Please look at the MultiArrayLayout message definition for documentation on all multiarrays. specification of data layout |
| 2 | `data` | `int32` | repeated | array of data (int8 range) |

## `msgs/std_msgs/multi_array_dimension.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-multiarraydimension)=
### MultiArrayDimension

完整名 `automsgs.msgs.std_msgs.MultiArrayDimension`；定义于 `msgs/std_msgs/multi_array_dimension.proto:24`。

This was originally provided as an example message. It is deprecated as of Foxy. It is recommended to create your own semantically meaningful message. However if you would like to continue using this please use the equivalent in example_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `label` | `string` | — | label of given dimension |
| 2 | `size` | `uint32` | — | size of given dimension (in type units) |
| 3 | `stride` | `uint32` | — | stride of given dimension |

## `msgs/std_msgs/multi_array_layout.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-multiarraylayout)=
### MultiArrayLayout

完整名 `automsgs.msgs.std_msgs.MultiArrayLayout`；定义于 `msgs/std_msgs/multi_array_layout.proto:22`。

Multi-dimensional array layout.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `dim` | [`MultiArrayDimension`](basic.md#msg-automsgs-msgs-std-msgs-multiarraydimension) | repeated | dimension properties |
| 2 | `data_offset` | `uint32` | — | padding bytes at front of data |

## `msgs/std_msgs/string.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-string)=
### String

完整名 `automsgs.msgs.std_msgs.String`；定义于 `msgs/std_msgs/string.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `string` | — | 包装的 string 值 † |

## `msgs/std_msgs/uint16.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint16)=
### UInt16

完整名 `automsgs.msgs.std_msgs.UInt16`；定义于 `msgs/std_msgs/uint16.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `uint32` | — | original uint16 |

## `msgs/std_msgs/uint16_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint16multiarray)=
### UInt16MultiArray

完整名 `automsgs.msgs.std_msgs.UInt16MultiArray`；定义于 `msgs/std_msgs/uint16_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `uint32` | repeated | original uint16 |

## `msgs/std_msgs/uint32.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint32)=
### UInt32

完整名 `automsgs.msgs.std_msgs.UInt32`；定义于 `msgs/std_msgs/uint32.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `uint32` | — | 包装的 uint32 值 † |

## `msgs/std_msgs/uint32_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint32multiarray)=
### UInt32MultiArray

完整名 `automsgs.msgs.std_msgs.UInt32MultiArray`；定义于 `msgs/std_msgs/uint32_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `uint32` | repeated | uint32 数组 † |

## `msgs/std_msgs/uint64.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint64)=
### UInt64

完整名 `automsgs.msgs.std_msgs.UInt64`；定义于 `msgs/std_msgs/uint64.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `uint64` | — | 包装的 uint64 值 † |

## `msgs/std_msgs/uint64_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint64multiarray)=
### UInt64MultiArray

完整名 `automsgs.msgs.std_msgs.UInt64MultiArray`；定义于 `msgs/std_msgs/uint64_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `uint64` | repeated | uint64 数组 † |

## `msgs/std_msgs/uint8.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint8)=
### UInt8

完整名 `automsgs.msgs.std_msgs.UInt8`；定义于 `msgs/std_msgs/uint8.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `uint32` | — | original uint8 |

## `msgs/std_msgs/uint8_multi_array.proto`

包：`automsgs.msgs.std_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-std-msgs-uint8multiarray)=
### UInt8MultiArray

完整名 `automsgs.msgs.std_msgs.UInt8MultiArray`；定义于 `msgs/std_msgs/uint8_multi_array.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `layout` | [`MultiArrayLayout`](basic.md#msg-automsgs-msgs-std-msgs-multiarraylayout) | — | 数组布局：维度与步长 † |
| 2 | `data` | `uint32` | repeated | original uint8 |

## `msgs/unique_identifier_msgs/uuid.proto`

包：`automsgs.msgs.unique_identifier_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-unique-identifier-msgs-uuid)=
### UUID

完整名 `automsgs.msgs.unique_identifier_msgs.UUID`；定义于 `msgs/unique_identifier_msgs/uuid.proto:22`。

A universally unique identifier (UUID). http://en.wikipedia.org/wiki/Universally_unique_identifier http://tools.ietf.org/html/rfc4122.html

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `uuid` | `bytes` | — | 16-byte UUID payload (unique_identifier_msgs/UUID.uuid). |

## 小结

本页共 36 个消息、1 个枚举（7 个枚举值）、57 个字段；33 个字段在 proto 里有注释，另有 24 个字段的说明来自 notes 登记，合计 57 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
