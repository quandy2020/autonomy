# 可视化

覆盖 34 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/visualization_msgs/bounding_box.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-boundingbox)=
### BoundingBox

完整名 `automsgs.msgs.visualization_msgs.BoundingBox`；定义于 `msgs/visualization_msgs/bounding_box.proto:25`。

Oriented 3D bounding box with optional score and discrete label. Distinct from vision_msgs BoundingBox3D (adds @c value / @c label).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of @c pose / @c dimensions. |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | Center pose of the box (position + orientation). |
| 3 | `dimensions` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | Full extents along the box local X / Y / Z axes (meters). |
| 4 | `value` | `float` | — | Confidence / score in [0, 1] (or domain-specific scale). |
| 5 | `label` | `uint32` | — | Discrete class / instance label id. |

## `msgs/visualization_msgs/bounding_box_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-boundingboxarray)=
### BoundingBoxArray

完整名 `automsgs.msgs.visualization_msgs.BoundingBoxArray`；定义于 `msgs/visualization_msgs/bounding_box_array.proto:23`。

Array of @ref BoundingBox detections / tracks.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `boxes` | [`BoundingBox`](visualization.md#msg-automsgs-msgs-visualization-msgs-boundingbox) | repeated | Boxes (each may also carry its own header). |

## `msgs/visualization_msgs/footstep.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-footstep)=
### Footstep

完整名 `automsgs.msgs.visualization_msgs.Footstep`；定义于 `msgs/visualization_msgs/footstep.proto:23`。

Single planned / executed footstep for biped visualization.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | Foot pose (sole frame) in the parent FootstepArray frame. |
| 2 | `leg` | [`Leg`](visualization.md#msg-automsgs-msgs-visualization-msgs-footstep-leg) | — | 左/右脚标识 † |
| 3 | `duration` | `float` | — | Nominal duration of this step (seconds). |
| 4 | `footstep_group` | `uint32` | — | Logical group / phase id for multi-step sequences. |
| 5 | `dimensions` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | Foot box extents (length, width, height) in meters. |
| 6 | `swing_height` | `float` | — | Peak swing height above the ground plane (meters). |

(msg-automsgs-msgs-visualization-msgs-footstep-leg)=
### 枚举 Leg

完整名 `automsgs.msgs.visualization_msgs.Footstep.Leg`；定义于 `msgs/visualization_msgs/footstep.proto:25`。

Which foot this step belongs to.

| 值 | 数值 |
|---|---|
| `RIGHT` | 0 |
| `LEFT` | 1 |

## `msgs/visualization_msgs/footstep_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-footsteparray)=
### FootstepArray

完整名 `automsgs.msgs.visualization_msgs.FootstepArray`；定义于 `msgs/visualization_msgs/footstep_array.proto:23`。

Ordered sequence of @ref Footstep poses for gait / planner visualization.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of all footstep poses. |
| 2 | `footsteps` | [`Footstep`](visualization.md#msg-automsgs-msgs-visualization-msgs-footstep) | repeated | 脚步列表 † |

## `msgs/visualization_msgs/hark_power.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-harkpower)=
### HarkPower

完整名 `automsgs.msgs.visualization_msgs.HarkPower`；定义于 `msgs/visualization_msgs/hark_power.proto:23`。

Directional acoustic power spectrum (HARK-style ambient sound display). Each entry is typically one angular bin around the sensor.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `powers` | `float` | repeated | Power values per direction bin (linear or dB; consumer-defined units). |

## `msgs/visualization_msgs/human_skeleton.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-humanskeleton)=
### HumanSkeleton

完整名 `automsgs.msgs.visualization_msgs.HumanSkeleton`；定义于 `msgs/visualization_msgs/human_skeleton.proto:23`。

Human skeleton as named bones represented by 3D segments.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of the bone segments. |
| 2 | `bone_names` | `string` | repeated | Bone names; index-aligned with @c bones when provided. |
| 3 | `bones` | [`Segment`](visualization.md#msg-automsgs-msgs-visualization-msgs-segment) | repeated | Bone geometry as start→end segments. |

## `msgs/visualization_msgs/human_skeleton_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-humanskeletonarray)=
### HumanSkeletonArray

完整名 `automsgs.msgs.visualization_msgs.HumanSkeletonArray`；定义于 `msgs/visualization_msgs/human_skeleton_array.proto:23`。

Array of human skeletons with optional track / person ids.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `human_ids` | `int32` | repeated | Person / track ids; index-aligned with @c skeletons when used. |
| 3 | `skeletons` | [`HumanSkeleton`](visualization.md#msg-automsgs-msgs-visualization-msgs-humanskeleton) | repeated | 人体骨架列表 † |

## `msgs/visualization_msgs/image_marker.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、2 个枚举。

(msg-automsgs-msgs-visualization-msgs-imagemarker)=
### ImageMarker

完整名 `automsgs.msgs.visualization_msgs.ImageMarker`；定义于 `msgs/visualization_msgs/image_marker.proto:25`。

2D overlay marker for images.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与图像坐标系 † |
| 2 | `ns` | `string` | — | 命名空间 † |
| 3 | `id` | `int32` | — | 标识；ns 与 id 共同确定一个标记 † |
| 4 | `type` | `Type` | — | 标记类型枚举 † |
| 5 | `action` | `Action` | — | 添加或删除 † |
| 6 | `position` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 位置 † |
| 7 | `scale` | `float` | — | 线宽，像素 † |
| 8 | `outline_color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 描边颜色 † |
| 9 | `filled` | `uint32` | — | 是否填充 † |
| 10 | `fill_color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 填充颜色 † |
| 11 | `lifetime` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 存活时长，0 为永久 † |
| 12 | `points` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | 点列表 † |
| 13 | `outline_colors` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | repeated | 逐点描边颜色 † |

(msg-automsgs-msgs-visualization-msgs-imagemarker-type)=
### 枚举 Type

完整名 `automsgs.msgs.visualization_msgs.ImageMarker.Type`；定义于 `msgs/visualization_msgs/image_marker.proto:26`。

| 值 | 数值 |
|---|---|
| `CIRCLE` | 0 |
| `LINE_STRIP` | 1 |
| `LINE_LIST` | 2 |
| `POLYGON` | 3 |
| `POINTS` | 4 |

(msg-automsgs-msgs-visualization-msgs-imagemarker-action)=
### 枚举 Action

完整名 `automsgs.msgs.visualization_msgs.ImageMarker.Action`；定义于 `msgs/visualization_msgs/image_marker.proto:34`。

| 值 | 数值 |
|---|---|
| `ADD` | 0 |
| `REMOVE` | 1 |

## `msgs/visualization_msgs/interactive_marker.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-interactivemarker)=
### InteractiveMarker

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarker`；定义于 `msgs/visualization_msgs/interactive_marker.proto:25`。

Interactive marker definition.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 交互标记位姿 † |
| 3 | `name` | `string` | — | 标记名 † |
| 4 | `description` | `string` | — | 说明 † |
| 5 | `scale` | `float` | — | 整体缩放 † |
| 6 | `menu_entries` | [`MenuEntry`](visualization.md#msg-automsgs-msgs-visualization-msgs-menuentry) | repeated | 右键菜单项 † |
| 7 | `controls` | [`InteractiveMarkerControl`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarkercontrol) | repeated | 交互控件列表 † |

## `msgs/visualization_msgs/interactive_marker_control.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、2 个枚举。

(msg-automsgs-msgs-visualization-msgs-interactivemarkercontrol)=
### InteractiveMarkerControl

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerControl`；定义于 `msgs/visualization_msgs/interactive_marker_control.proto:23`。

Control for an interactive marker.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `name` | `string` | — | 控件名 † |
| 2 | `orientation` | [`automsgs.msgs.geometry_msgs.Quaternion`](geometry.md#msg-automsgs-msgs-geometry-msgs-quaternion) | — | 控件朝向 † |
| 3 | `orientation_mode` | [`OrientationMode`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarkercontrol-orientationmode) | — | 朝向模式枚举 † |
| 4 | `interaction_mode` | [`InteractionMode`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarkercontrol-interactionmode) | — | 交互模式枚举 † |
| 5 | `always_visible` | `bool` | — | 是否始终可见 † |
| 6 | `markers` | [`Marker`](visualization.md#msg-automsgs-msgs-visualization-msgs-marker) | repeated | 控件内的可视化标记 † |
| 7 | `independent_marker_orientation` | `bool` | — | 标记是否独立定向 † |
| 8 | `description` | `string` | — | 说明 † |

(msg-automsgs-msgs-visualization-msgs-interactivemarkercontrol-orientationmode)=
### 枚举 OrientationMode

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerControl.OrientationMode`；定义于 `msgs/visualization_msgs/interactive_marker_control.proto:27`。

| 值 | 数值 |
|---|---|
| `INHERIT` | 0 |
| `FIXED` | 1 |
| `VIEW_FACING` | 2 |

(msg-automsgs-msgs-visualization-msgs-interactivemarkercontrol-interactionmode)=
### 枚举 InteractionMode

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerControl.InteractionMode`；定义于 `msgs/visualization_msgs/interactive_marker_control.proto:35`。

| 值 | 数值 |
|---|---|
| `NONE` | 0 |
| `MENU` | 1 |
| `BUTTON` | 2 |
| `MOVE_AXIS` | 3 |
| `MOVE_PLANE` | 4 |
| `ROTATE_AXIS` | 5 |
| `MOVE_ROTATE` | 6 |
| `MOVE_3D` | 7 |
| `ROTATE_3D` | 8 |
| `MOVE_ROTATE_3D` | 9 |

## `msgs/visualization_msgs/interactive_marker_feedback.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-interactivemarkerfeedback)=
### InteractiveMarkerFeedback

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerFeedback`；定义于 `msgs/visualization_msgs/interactive_marker_feedback.proto:24`。

Feedback from interactive marker GUI.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `client_id` | `string` | — | 客户端标识 † |
| 3 | `marker_name` | `string` | — | 标记名 † |
| 4 | `control_name` | `string` | — | 控件名 † |
| 5 | `event_type` | [`EventType`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarkerfeedback-eventtype) | — | 事件类型枚举 † |
| 6 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 事件发生时的位姿 † |
| 7 | `menu_entry_id` | `uint32` | — | 被点击的菜单项 † |
| 8 | `mouse_point` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 鼠标在标记坐标系中的位置 † |
| 9 | `mouse_point_valid` | `bool` | — | 鼠标位置是否有效 † |

(msg-automsgs-msgs-visualization-msgs-interactivemarkerfeedback-eventtype)=
### 枚举 EventType

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerFeedback.EventType`；定义于 `msgs/visualization_msgs/interactive_marker_feedback.proto:30`。

| 值 | 数值 |
|---|---|
| `KEEP_ALIVE` | 0 |
| `POSE_UPDATE` | 1 |
| `MENU_SELECT` | 2 |
| `BUTTON_CLICK` | 3 |
| `MOUSE_DOWN` | 4 |
| `MOUSE_UP` | 5 |

## `msgs/visualization_msgs/interactive_marker_init.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-interactivemarkerinit)=
### InteractiveMarkerInit

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerInit`；定义于 `msgs/visualization_msgs/interactive_marker_init.proto:22`。

Initial full state of interactive markers.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `server_id` | `string` | — | 服务端标识 † |
| 2 | `seq_num` | `uint64` | — | 序号 † |
| 3 | `markers` | [`InteractiveMarker`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarker) | repeated | 全量标记 † |

## `msgs/visualization_msgs/interactive_marker_pose.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-interactivemarkerpose)=
### InteractiveMarkerPose

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerPose`；定义于 `msgs/visualization_msgs/interactive_marker_pose.proto:23`。

Pose of an interactive marker.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 标记位姿 † |
| 3 | `name` | `string` | — | 标记名 † |

## `msgs/visualization_msgs/interactive_marker_update.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-interactivemarkerupdate)=
### InteractiveMarkerUpdate

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerUpdate`；定义于 `msgs/visualization_msgs/interactive_marker_update.proto:23`。

Incremental update or keep-alive for interactive markers.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `server_id` | `string` | — | 服务端标识 † |
| 2 | `seq_num` | `uint64` | — | 序号 † |
| 3 | `type` | [`UpdateType`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarkerupdate-updatetype) | — | 更新类型枚举 † |
| 4 | `markers` | [`InteractiveMarker`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarker) | repeated | 新增或修改的标记 † |
| 5 | `poses` | [`InteractiveMarkerPose`](visualization.md#msg-automsgs-msgs-visualization-msgs-interactivemarkerpose) | repeated | 位姿更新 † |
| 6 | `erases` | `string` | repeated | 要删除的标记名 † |

(msg-automsgs-msgs-visualization-msgs-interactivemarkerupdate-updatetype)=
### 枚举 UpdateType

完整名 `automsgs.msgs.visualization_msgs.InteractiveMarkerUpdate.UpdateType`；定义于 `msgs/visualization_msgs/interactive_marker_update.proto:27`。

| 值 | 数值 |
|---|---|
| `KEEP_ALIVE` | 0 |
| `UPDATE` | 1 |

## `msgs/visualization_msgs/marker.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、2 个枚举。

(msg-automsgs-msgs-visualization-msgs-marker)=
### Marker

完整名 `automsgs.msgs.visualization_msgs.Marker`；定义于 `msgs/visualization_msgs/marker.proto:30`。

Generic visualization marker.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间戳与参考坐标系 † |
| 2 | `ns` | `string` | — | 命名空间 † |
| 3 | `id` | `int32` | — | 标识；ns 与 id 共同确定一个标记 † |
| 4 | `type` | `Type` | — | 形状类型枚举 † |
| 5 | `action` | `Action` | — | 添加、修改或删除 † |
| 6 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 标记在 header.frame_id 下的位姿 † |
| 7 | `scale` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 尺寸，米；线宽类标记用单分量 † |
| 8 | `color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 颜色，RGBA 各 0 到 1 † |
| 9 | `lifetime` | [`automsgs.msgs.builtin_interfaces.Duration`](basic.md#msg-automsgs-msgs-builtin-interfaces-duration) | — | 存活时长，0 表示永久 † |
| 10 | `frame_locked` | `bool` | — | 是否锁定在指定帧，不随 TF 移动 † |
| 11 | `points` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | 点列表，用于线、点与三角列表 † |
| 12 | `colors` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | repeated | 逐点颜色 † |
| 13 | `texture_resource` | `string` | — | 贴图资源路径 † |
| 14 | `texture` | [`automsgs.msgs.sensor_msgs.CompressedImage`](sensor.md#msg-automsgs-msgs-sensor-msgs-compressedimage) | — | 内嵌贴图 † |
| 15 | `uv_coordinates` | [`UVCoordinate`](visualization.md#msg-automsgs-msgs-visualization-msgs-uvcoordinate) | repeated | 逐点 UV 坐标 † |
| 16 | `text` | `string` | — | 文本内容 † |
| 17 | `mesh_resource` | `string` | — | 网格资源路径 † |
| 18 | `mesh_file` | [`MeshFile`](visualization.md#msg-automsgs-msgs-visualization-msgs-meshfile) | — | 内嵌网格 † |
| 19 | `mesh_use_embedded_materials` | `bool` | — | 是否使用网格自带材质 † |

(msg-automsgs-msgs-visualization-msgs-marker-type)=
### 枚举 Type

完整名 `automsgs.msgs.visualization_msgs.Marker.Type`；定义于 `msgs/visualization_msgs/marker.proto:32`。

Marker types.

| 值 | 数值 |
|---|---|
| `ARROW` | 0 |
| `CUBE` | 1 |
| `SPHERE` | 2 |
| `CYLINDER` | 3 |
| `LINE_STRIP` | 4 |
| `LINE_LIST` | 5 |
| `CUBE_LIST` | 6 |
| `SPHERE_LIST` | 7 |
| `POINTS` | 8 |
| `TEXT_VIEW_FACING` | 9 |
| `MESH_RESOURCE` | 10 |
| `TRIANGLE_LIST` | 11 |

(msg-automsgs-msgs-visualization-msgs-marker-action)=
### 枚举 Action

完整名 `automsgs.msgs.visualization_msgs.Marker.Action`；定义于 `msgs/visualization_msgs/marker.proto:48`。

Actions.

| 值 | 数值 |
|---|---|
| `ADD` | 0 |
| `MODIFY` | 0 |
| `DELETE` | 2 |
| `DELETEALL` | 3 |

## `msgs/visualization_msgs/marker_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-markerarray)=
### MarkerArray

完整名 `automsgs.msgs.visualization_msgs.MarkerArray`；定义于 `msgs/visualization_msgs/marker_array.proto:22`。

Array of markers.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `markers` | [`Marker`](visualization.md#msg-automsgs-msgs-visualization-msgs-marker) | repeated | 一组标记 † |

## `msgs/visualization_msgs/menu_entry.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-menuentry)=
### MenuEntry

完整名 `automsgs.msgs.visualization_msgs.MenuEntry`；定义于 `msgs/visualization_msgs/menu_entry.proto:20`。

Menu entry for interactive marker.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `uint32` | — | 菜单项编号 † |
| 2 | `parent_id` | `uint32` | — | 父菜单项编号 † |
| 3 | `title` | `string` | — | 显示文本 † |
| 4 | `command` | `string` | — | 命令字符串 † |
| 5 | `command_type` | [`CommandType`](visualization.md#msg-automsgs-msgs-visualization-msgs-menuentry-commandtype) | — | 命令类型枚举 † |

(msg-automsgs-msgs-visualization-msgs-menuentry-commandtype)=
### 枚举 CommandType

完整名 `automsgs.msgs.visualization_msgs.MenuEntry.CommandType`；定义于 `msgs/visualization_msgs/menu_entry.proto:26`。

| 值 | 数值 |
|---|---|
| `FEEDBACK` | 0 |
| `ROSRUN` | 1 |
| `ROSLAUNCH` | 2 |

## `msgs/visualization_msgs/mesh_file.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-meshfile)=
### MeshFile

完整名 `automsgs.msgs.visualization_msgs.MeshFile`；定义于 `msgs/visualization_msgs/mesh_file.proto:20`。

Raw mesh file contents.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `filename` | `string` | — | 文件名 † |
| 2 | `data` | `bytes` | — | 文件内容 † |

## `msgs/visualization_msgs/object_fit_command.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-objectfitcommand)=
### ObjectFitCommand

完整名 `automsgs.msgs.visualization_msgs.ObjectFitCommand`；定义于 `msgs/visualization_msgs/object_fit_command.proto:20`。

Operator command for object-fit / selection tools in the visualizer.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `command` | `Command` | — | 命令枚举 † |

(msg-automsgs-msgs-visualization-msgs-objectfitcommand-command)=
### 枚举 Command

完整名 `automsgs.msgs.visualization_msgs.ObjectFitCommand.Command`；定义于 `msgs/visualization_msgs/object_fit_command.proto:22`。

Fit operator action.

| 值 | 数值 | 说明 |
|---|---|---|
| `FIT` | 0 | Fit the current selection / camera to the object. |
| `CLEAR` | 1 | Clear the active fit / selection. |

## `msgs/visualization_msgs/overlay_menu.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-overlaymenu)=
### OverlayMenu

完整名 `automsgs.msgs.visualization_msgs.OverlayMenu`；定义于 `msgs/visualization_msgs/overlay_menu.proto:22`。

2D HUD menu overlay with a highlighted selection index.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `action` | `Action` | — | 显示或关闭 † |
| 2 | `current_index` | `uint32` | — | Zero-based index of the highlighted menu entry. |
| 3 | `menus` | `string` | repeated | Ordered menu entry labels. |
| 4 | `title` | `string` | — | Optional title shown above the menu entries. |
| 5 | `bg_color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | Background color. |
| 6 | `fg_color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | Foreground / text color. |

(msg-automsgs-msgs-visualization-msgs-overlaymenu-action)=
### 枚举 Action

完整名 `automsgs.msgs.visualization_msgs.OverlayMenu.Action`；定义于 `msgs/visualization_msgs/overlay_menu.proto:24`。

Menu interaction action.

| 值 | 数值 | 说明 |
|---|---|---|
| `ACTION_SELECT` | 0 | Keep the menu open / update selection. |
| `ACTION_CLOSE` | 1 | Close / dismiss the menu. |

## `msgs/visualization_msgs/overlay_text.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-overlaytext)=
### OverlayText

完整名 `automsgs.msgs.visualization_msgs.OverlayText`；定义于 `msgs/visualization_msgs/overlay_text.proto:22`。

2D HUD text overlay drawn in screen / viewport coordinates.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `action` | `Action` | — | 添加或删除 † |
| 2 | `width` | `int32` | — | Overlay width in pixels. |
| 3 | `height` | `int32` | — | Overlay height in pixels. |
| 4 | `left` | `int32` | — | Left edge offset from the viewport origin (pixels). |
| 5 | `top` | `int32` | — | Top edge offset from the viewport origin (pixels). |
| 6 | `bg_color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | Background fill color (RGBA, typically with alpha). |
| 7 | `line_width` | `int32` | — | Optional border / outline width in pixels. |
| 8 | `text_size` | `float` | — | Font size in points (or display units used by the renderer). |
| 9 | `font` | `string` | — | Font family name (empty → renderer default). |
| 10 | `fg_color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | Foreground text color. |
| 11 | `text` | `string` | — | UTF-8 text content to render. |

(msg-automsgs-msgs-visualization-msgs-overlaytext-action)=
### 枚举 Action

完整名 `automsgs.msgs.visualization_msgs.OverlayText.Action`；定义于 `msgs/visualization_msgs/overlay_text.proto:24`。

Overlay lifecycle action.

| 值 | 数值 | 说明 |
|---|---|---|
| `ACTION_ADD` | 0 | Create or update the overlay. |
| `ACTION_DELETE` | 1 | Remove the overlay. |

## `msgs/visualization_msgs/pictogram.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、2 个枚举。

(msg-automsgs-msgs-visualization-msgs-pictogram)=
### Pictogram

完整名 `automsgs.msgs.visualization_msgs.Pictogram`；定义于 `msgs/visualization_msgs/pictogram.proto:24`。

3D pictogram / icon glyph (or short string) rendered at a pose.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of @c pose. |
| 2 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | Pose of the pictogram in @c header.frame_id. |
| 3 | `action` | `Action` | — | 动作枚举 † |
| 4 | `mode` | [`Mode`](visualization.md#msg-automsgs-msgs-visualization-msgs-pictogram-mode) | — | 显示模式枚举 † |
| 5 | `character` | `string` | — | Glyph id or string content (see @c mode). |
| 6 | `size` | `double` | — | Visual size in meters (approximate glyph height). |
| 7 | `ttl` | `double` | — | Time-to-live in seconds (0 → keep until deleted). |
| 8 | `speed` | `double` | — | Animation speed (units depend on @c action). |
| 9 | `color` | [`automsgs.msgs.std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | Glyph / text color. |

(msg-automsgs-msgs-visualization-msgs-pictogram-action)=
### 枚举 Action

完整名 `automsgs.msgs.visualization_msgs.Pictogram.Action`；定义于 `msgs/visualization_msgs/pictogram.proto:26`。

Lifecycle and animation actions.

| 值 | 数值 | 说明 |
|---|---|---|
| `ADD` | 0 | Create or update. |
| `DELETE` | 1 | Remove. |
| `ROTATE_Z` | 2 | Continuous rotation about Z. |
| `ROTATE_Y` | 3 | Continuous rotation about Y. |
| `ROTATE_X` | 4 | Continuous rotation about X. |
| `JUMP` | 5 | Continuous jump / bounce animation. |
| `JUMP_ONCE` | 6 | Single jump then settle. |

(msg-automsgs-msgs-visualization-msgs-pictogram-mode)=
### 枚举 Mode

完整名 `automsgs.msgs.visualization_msgs.Pictogram.Mode`；定义于 `msgs/visualization_msgs/pictogram.proto:37`。

How @c character is interpreted.

| 值 | 数值 | 说明 |
|---|---|---|
| `PICTOGRAM_MODE` | 0 | Font-awesome / pictogram glyph id. |
| `STRING_MODE` | 1 | Literal UTF-8 string. |

## `msgs/visualization_msgs/pictogram_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-pictogramarray)=
### PictogramArray

完整名 `automsgs.msgs.visualization_msgs.PictogramArray`；定义于 `msgs/visualization_msgs/pictogram_array.proto:23`。

Array of @ref Pictogram entries sharing a common stamp / frame.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `pictograms` | [`Pictogram`](visualization.md#msg-automsgs-msgs-visualization-msgs-pictogram) | repeated | Pictograms to display (each may carry its own pose header). |

## `msgs/visualization_msgs/polygon_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-polygonarray)=
### PolygonArray

完整名 `automsgs.msgs.visualization_msgs.PolygonArray`；定义于 `msgs/visualization_msgs/polygon_array.proto:23`。

Array of stamped polygons with optional parallel label / likelihood arrays.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `polygons` | [`automsgs.msgs.geometry_msgs.PolygonStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-polygonstamped) | repeated | Polygons (each stamped with its own frame when set). |
| 3 | `labels` | `uint32` | repeated | Optional class / instance labels; index-aligned with @c polygons when used. |
| 4 | `likelihood` | `float` | repeated | Optional confidence scores; index-aligned with @c polygons when used. |

## `msgs/visualization_msgs/record_command.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-visualization-msgs-recordcommand)=
### RecordCommand

完整名 `automsgs.msgs.visualization_msgs.RecordCommand`；定义于 `msgs/visualization_msgs/record_command.proto:20`。

Operator command to start / stop recording or play back a file.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `command` | `Command` | — | 命令枚举 † |
| 2 | `file` | `string` | — | Target file path (empty when unused by @c command). |

(msg-automsgs-msgs-visualization-msgs-recordcommand-command)=
### 枚举 Command

完整名 `automsgs.msgs.visualization_msgs.RecordCommand.Command`；定义于 `msgs/visualization_msgs/record_command.proto:22`。

Recorder / player action.

| 值 | 数值 | 说明 |
|---|---|---|
| `PLAY` | 0 | Play @c file. |
| `RECORD` | 1 | Start recording to @c file. |
| `STOP` | 2 | Stop recording or playback. |

## `msgs/visualization_msgs/segment.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-segment)=
### Segment

完整名 `automsgs.msgs.visualization_msgs.Segment`；定义于 `msgs/visualization_msgs/segment.proto:23`。

3D line segment defined by start and end points.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of @c start_point / @c end_point. |
| 2 | `start_point` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | Segment start (meters). |
| 3 | `end_point` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | Segment end (meters). |

## `msgs/visualization_msgs/segment_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-segmentarray)=
### SegmentArray

完整名 `automsgs.msgs.visualization_msgs.SegmentArray`；定义于 `msgs/visualization_msgs/segment_array.proto:23`。

Array of @ref Segment primitives for line / edge visualization.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `segments` | [`Segment`](visualization.md#msg-automsgs-msgs-visualization-msgs-segment) | repeated | 线段列表 † |

## `msgs/visualization_msgs/simple_occupancy_grid.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-simpleoccupancygrid)=
### SimpleOccupancyGrid

完整名 `automsgs.msgs.visualization_msgs.SimpleOccupancyGrid`；定义于 `msgs/visualization_msgs/simple_occupancy_grid.proto:23`。

Planar occupancy grid: plane coefficients + occupied cell centers.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of @c cells. |
| 2 | `coefficients` | `float` | repeated | Plane coefficients [a, b, c, d] for ax + by + cz + d = 0 (length 4). |
| 3 | `resolution` | `float` | — | Cell size / spacing in meters. |
| 4 | `cells` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | Occupied cell centers projected onto the plane. |

## `msgs/visualization_msgs/simple_occupancy_grid_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-simpleoccupancygridarray)=
### SimpleOccupancyGridArray

完整名 `automsgs.msgs.visualization_msgs.SimpleOccupancyGridArray`；定义于 `msgs/visualization_msgs/simple_occupancy_grid_array.proto:23`。

Array of @ref SimpleOccupancyGrid layers / patches.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `grids` | [`SimpleOccupancyGrid`](visualization.md#msg-automsgs-msgs-visualization-msgs-simpleoccupancygrid) | repeated | 栅格列表 † |

## `msgs/visualization_msgs/string_stamped.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-stringstamped)=
### StringStamped

完整名 `automsgs.msgs.visualization_msgs.StringStamped`；定义于 `msgs/visualization_msgs/string_stamped.proto:22`。

Timestamped string payload (commands, status text, etc.).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `data` | `string` | — | UTF-8 string payload. |

## `msgs/visualization_msgs/torus.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-torus)=
### Torus

完整名 `automsgs.msgs.visualization_msgs.Torus`；定义于 `msgs/visualization_msgs/torus.proto:23`。

Torus (ring) primitive: major / minor radii about a center pose.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Frame of @c pose. |
| 2 | `failure` | `bool` | — | @c true when estimation / detection failed (visualizers may hide or flag). |
| 3 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | Center pose; torus lies in the local XY plane by convention. |
| 4 | `large_radius` | `double` | — | Distance from center to tube centerline (meters). |
| 5 | `small_radius` | `double` | — | Tube (minor) radius (meters). |

## `msgs/visualization_msgs/torus_array.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-torusarray)=
### TorusArray

完整名 `automsgs.msgs.visualization_msgs.TorusArray`；定义于 `msgs/visualization_msgs/torus_array.proto:23`。

Array of @ref Torus primitives.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `toruses` | [`Torus`](visualization.md#msg-automsgs-msgs-visualization-msgs-torus) | repeated | 圆环列表 † |

## `msgs/visualization_msgs/uv_coordinate.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-uvcoordinate)=
### UVCoordinate

完整名 `automsgs.msgs.visualization_msgs.UVCoordinate`；定义于 `msgs/visualization_msgs/uv_coordinate.proto:20`。

Location of the pixel as a ratio of the width/height of a 2D texture.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `u` | `float` | — | u 纹理坐标，0 到 1 † |
| 2 | `v` | `float` | — | v 纹理坐标，0 到 1 † |

## `msgs/visualization_msgs/yes_no.proto`

包：`automsgs.msgs.visualization_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-visualization-msgs-yesno)=
### YesNo

完整名 `automsgs.msgs.visualization_msgs.YesNo`；定义于 `msgs/visualization_msgs/yes_no.proto:20`。

Binary operator response from a Yes / No UI panel.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `yes` | `bool` | — | @c true for Yes, @c false for No. |

## 小结

本页共 34 个消息、16 个枚举（67 个枚举值）、157 个字段；58 个字段在 proto 里有注释，另有 99 个字段的说明来自 notes 登记，合计 157 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
