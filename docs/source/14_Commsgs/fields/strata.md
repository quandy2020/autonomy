# 分层地图与规划

覆盖 9 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/strata_msgs/canvas_label.proto`

包：`automsgs.msgs.strata_msgs`。3 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-canvaslabelstyle)=
### CanvasLabelStyle

完整名 `automsgs.msgs.strata_msgs.CanvasLabelStyle`；定义于 `msgs/strata_msgs/canvas_label.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `font` | `string` | — | 字体 † |
| 2 | `text_color` | [`std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 文字颜色 † |
| 3 | `halo_color` | [`std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 描边颜色 † |
| 4 | `halo_blur` | `float` | — | 描边模糊半径，像素 † |
| 5 | `padding` | `int32` | — | 内边距，像素 † |

(msg-automsgs-msgs-strata-msgs-canvaslabel)=
### CanvasLabel

完整名 `automsgs.msgs.strata_msgs.CanvasLabel`；定义于 `msgs/strata_msgs/canvas_label.proto:31`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 标签标识 † |
| 3 | `position` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 锚点位置 † |
| 4 | `label` | `string` | — | 文本 † |
| 5 | `visible` | `bool` | — | 是否显示 † |

(msg-automsgs-msgs-strata-msgs-canvaslabelarray)=
### CanvasLabelArray

完整名 `automsgs.msgs.strata_msgs.CanvasLabelArray`；定义于 `msgs/strata_msgs/canvas_label.proto:39`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `labels` | [`CanvasLabel`](strata.md#msg-automsgs-msgs-strata-msgs-canvaslabel) | repeated | 标签列表 † |
| 3 | `style` | [`CanvasLabelStyle`](strata.md#msg-automsgs-msgs-strata-msgs-canvaslabelstyle) | — | 统一文本样式 † |

## `msgs/strata_msgs/floor_info.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-floorinfo)=
### FloorInfo

完整名 `automsgs.msgs.strata_msgs.FloorInfo`；定义于 `msgs/strata_msgs/floor_info.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 楼层标识 † |
| 2 | `name` | `string` | — | 楼层名 † |
| 3 | `level` | `int32` | — | 楼层序号 † |
| 4 | `slam_image_path` | `string` | — | 该层 SLAM 底图路径 † |
| 5 | `start_x` | `double` | — | 底图原点的 x 坐标 † |
| 6 | `start_y` | `double` | — | 底图原点的 y 坐标 † |
| 7 | `x_grid_count` | `int32` | — | x 方向格数 † |
| 8 | `y_grid_count` | `int32` | — | y 方向格数 † |
| 9 | `resolution` | `double` | — | 每格边长，米 † |

(msg-automsgs-msgs-strata-msgs-floorinfoarray)=
### FloorInfoArray

完整名 `automsgs.msgs.strata_msgs.FloorInfoArray`；定义于 `msgs/strata_msgs/floor_info.proto:33`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `floors` | [`FloorInfo`](strata.md#msg-automsgs-msgs-strata-msgs-floorinfo) | repeated | 楼层列表 † |
| 3 | `active_floor_id` | `string` | — | 当前楼层标识 † |

## `msgs/strata_msgs/iot_bubble.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-iotbubble)=
### IotBubble

完整名 `automsgs.msgs.strata_msgs.IotBubble`；定义于 `msgs/strata_msgs/iot_bubble.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 气泡标识 † |
| 3 | `event_type` | `string` | — | 事件类型 † |
| 4 | `position` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 气泡锚点位置 † |
| 5 | `message` | `string` | — | 气泡文本 † |
| 6 | `expire_at_ms` | `int64` | — | 过期时间，Unix 毫秒 † |
| 7 | `visible` | `bool` | — | 是否显示 † |

(msg-automsgs-msgs-strata-msgs-iotbubblearray)=
### IotBubbleArray

完整名 `automsgs.msgs.strata_msgs.IotBubbleArray`；定义于 `msgs/strata_msgs/iot_bubble.proto:32`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `bubbles` | [`IotBubble`](strata.md#msg-automsgs-msgs-strata-msgs-iotbubble) | repeated | 气泡列表 † |

## `msgs/strata_msgs/label_bubble.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-labelbubble)=
### LabelBubble

完整名 `automsgs.msgs.strata_msgs.LabelBubble`；定义于 `msgs/strata_msgs/label_bubble.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `lng_lat` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 经纬度坐标：x 经度、y 纬度、z 高程（autonomy/map/strata/types.hpp 的 LngLat 定义） † |
| 3 | `html` | `string` | — | 气泡的 HTML 内容 † |
| 4 | `offset_x` | `float` | — | 相对锚点的横向偏移，像素 † |
| 5 | `offset_y` | `float` | — | 纵向偏移，像素 † |
| 6 | `visible` | `bool` | — | 是否显示 † |

(msg-automsgs-msgs-strata-msgs-labelbubblearray)=
### LabelBubbleArray

完整名 `automsgs.msgs.strata_msgs.LabelBubbleArray`；定义于 `msgs/strata_msgs/label_bubble.proto:31`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `bubbles` | [`LabelBubble`](strata.md#msg-automsgs-msgs-strata-msgs-labelbubble) | repeated | 标签气泡列表 † |

## `msgs/strata_msgs/poi_marker.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-poimarker)=
### PoiMarker

完整名 `automsgs.msgs.strata_msgs.PoiMarker`；定义于 `msgs/strata_msgs/poi_marker.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 兴趣点标识 † |
| 3 | `lng_lat` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 经纬度坐标：x 经度、y 纬度、z 高程（autonomy/map/strata/types.hpp 的 LngLat 定义） † |
| 4 | `rotation_deg` | `double` | — | 图标旋转角，度 † |
| 5 | `name` | `string` | — | 兴趣点名 † |
| 6 | `selected` | `bool` | — | 是否选中 † |

(msg-automsgs-msgs-strata-msgs-poimarkerarray)=
### PoiMarkerArray

完整名 `automsgs.msgs.strata_msgs.PoiMarkerArray`；定义于 `msgs/strata_msgs/poi_marker.proto:31`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `markers` | [`PoiMarker`](strata.md#msg-automsgs-msgs-strata-msgs-poimarker) | repeated | 兴趣点列表 † |

## `msgs/strata_msgs/road_graph.proto`

包：`automsgs.msgs.strata_msgs`。3 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-graphnode)=
### GraphNode

完整名 `automsgs.msgs.strata_msgs.GraphNode`；定义于 `msgs/strata_msgs/road_graph.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 节点标识 † |
| 2 | `type` | `string` | — | 节点类型 † |
| 3 | `coordinates` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 节点坐标 † |

(msg-automsgs-msgs-strata-msgs-graphedge)=
### GraphEdge

完整名 `automsgs.msgs.strata_msgs.GraphEdge`；定义于 `msgs/strata_msgs/road_graph.proto:28`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 边标识 † |
| 2 | `from` | `string` | — | 起点节点标识 † |
| 3 | `to` | `string` | — | 终点节点标识 † |
| 4 | `weight` | `double` | — | 边权，通常是距离或代价 † |

(msg-automsgs-msgs-strata-msgs-roadgraph)=
### RoadGraph

完整名 `automsgs.msgs.strata_msgs.RoadGraph`；定义于 `msgs/strata_msgs/road_graph.proto:35`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `nodes` | [`GraphNode`](strata.md#msg-automsgs-msgs-strata-msgs-graphnode) | repeated | 节点列表 † |
| 3 | `edges` | [`GraphEdge`](strata.md#msg-automsgs-msgs-strata-msgs-graphedge) | repeated | 边列表 † |

## `msgs/strata_msgs/robot_3d_layer.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-robot3dlayer)=
### Robot3DLayer

完整名 `automsgs.msgs.strata_msgs.Robot3DLayer`；定义于 `msgs/strata_msgs/robot_3d_layer.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 图层标识 † |
| 3 | `robot_id` | `string` | — | 机器人标识 † |
| 4 | `model_url` | `string` | — | 三维模型地址 † |
| 5 | `scale` | `double` | — | 模型缩放 † |
| 6 | `offset` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 相对锚点的偏移 † |
| 7 | `rotation_deg` | `double` | — | 整体旋转角，度 † |
| 8 | `position` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 机器人位置 † |
| 9 | `heading_deg` | `double` | — | 机器人朝向，度 † |
| 10 | `status` | `string` | — | 状态文本 † |
| 11 | `visible` | `bool` | — | 是否显示 † |
| 12 | `rotate_x` | `double` | — | 模型 x 轴旋转，度 † |
| 13 | `rotate_y` | `double` | — | 模型 y 轴旋转，度 † |
| 14 | `rotate_z` | `double` | — | 模型 z 轴旋转，度 † |
| 15 | `meters_scale` | `double` | — | 模型单位到米的换算系数 † |
| 16 | `default_animation` | `string` | — | 默认动画名 † |

(msg-automsgs-msgs-strata-msgs-robot3dlayerarray)=
### Robot3DLayerArray

完整名 `automsgs.msgs.strata_msgs.Robot3DLayerArray`；定义于 `msgs/strata_msgs/robot_3d_layer.proto:41`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `layers` | [`Robot3DLayer`](strata.md#msg-automsgs-msgs-strata-msgs-robot3dlayer) | repeated | 三维机器人图层列表 † |

## `msgs/strata_msgs/robot_marker.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-robotmarker)=
### RobotMarker

完整名 `automsgs.msgs.strata_msgs.RobotMarker`；定义于 `msgs/strata_msgs/robot_marker.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 机器人标识 † |
| 3 | `lng_lat` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 经纬度坐标：x 经度、y 纬度、z 高程（autonomy/map/strata/types.hpp 的 LngLat 定义） † |
| 4 | `rotation_deg` | `double` | — | 朝向，度 † |
| 5 | `name` | `string` | — | 显示名 † |
| 6 | `status` | `string` | — | 状态文本 † |
| 7 | `battery` | `float` | — | 电量百分比 † |

(msg-automsgs-msgs-strata-msgs-robotmarkerarray)=
### RobotMarkerArray

完整名 `automsgs.msgs.strata_msgs.RobotMarkerArray`；定义于 `msgs/strata_msgs/robot_marker.proto:32`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `robots` | [`RobotMarker`](strata.md#msg-automsgs-msgs-strata-msgs-robotmarker) | repeated | 机器人标记列表 † |

## `msgs/strata_msgs/semantic_zone.proto`

包：`automsgs.msgs.strata_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-strata-msgs-semanticzone)=
### SemanticZone

完整名 `automsgs.msgs.strata_msgs.SemanticZone`；定义于 `msgs/strata_msgs/semantic_zone.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `id` | `string` | — | 区域标识 † |
| 3 | `zone_type` | `string` | — | 区域类型 † |
| 4 | `polygon` | [`geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | 区域多边形顶点 † |
| 5 | `fill_color` | [`std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 填充颜色 † |
| 6 | `fill_opacity` | `float` | — | 填充透明度，0 到 1 † |
| 7 | `outline_color` | [`std_msgs.ColorRGBA`](basic.md#msg-automsgs-msgs-std-msgs-colorrgba) | — | 描边颜色 † |
| 8 | `outline_width` | `float` | — | 描边宽度，像素 † |
| 9 | `label` | `string` | — | 区域文本 † |

(msg-automsgs-msgs-strata-msgs-semanticzonearray)=
### SemanticZoneArray

完整名 `automsgs.msgs.strata_msgs.SemanticZoneArray`；定义于 `msgs/strata_msgs/semantic_zone.proto:35`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `zones` | [`SemanticZone`](strata.md#msg-automsgs-msgs-strata-msgs-semanticzone) | repeated | 区域列表 † |

## 小结

本页共 20 个消息、0 个枚举（0 个枚举值）、98 个字段；0 个字段在 proto 里有注释，另有 98 个字段的说明来自 notes 登记，合计 98 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
