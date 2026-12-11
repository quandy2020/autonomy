# 地图、定位与人形导航

覆盖 24 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `msgs/hunav_msgs/agent.proto`

包：`automsgs.msgs.hunav_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-hunav-msgs-agent)=
### Agent

完整名 `automsgs.msgs.hunav_msgs.Agent`；定义于 `msgs/hunav_msgs/agent.proto:25`。

One HuNav pedestrian / robot agent (mirrors hunav_msgs/Agent.msg).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `int32` | — | 智能体编号 † |
| 2 | `type` | `Type` | — | 类型枚举 † |
| 3 | `skin` | `uint32` | — | Character / skin index (Isaac People model selection, Gazebo skins, …). |
| 4 | `name` | `string` | — | 名称 † |
| 5 | `group_id` | `int32` | — | 分组编号 † |
| 6 | `position` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 位置 † |
| 7 | `yaw` | `float` | — | 朝向，弧度 † |
| 8 | `velocity` | [`automsgs.msgs.geometry_msgs.Twist`](geometry.md#msg-automsgs-msgs-geometry-msgs-twist) | — | 当前速度 † |
| 9 | `desired_velocity` | `float` | — | 期望速度 † |
| 10 | `radius` | `float` | — | 半径，米 † |
| 11 | `linear_vel` | `float` | — | 线速度 † |
| 12 | `angular_vel` | `float` | — | 角速度 † |
| 13 | `behavior` | [`AgentBehavior`](map.md#msg-automsgs-msgs-hunav-msgs-agentbehavior) | — | 行为描述 † |
| 14 | `goals` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | repeated | 目标点列表 † |
| 15 | `cyclic_goals` | `bool` | — | 目标是否循环 † |
| 16 | `goal_radius` | `float` | — | 到达半径，米 † |
| 17 | `closest_obs` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | Nearby obstacle sample points (ray hits); far sentinel ≈ 1e4 when no hit. |

(msg-automsgs-msgs-hunav-msgs-agent-type)=
### 枚举 Type

完整名 `automsgs.msgs.hunav_msgs.Agent.Type`；定义于 `msgs/hunav_msgs/agent.proto:26`。

| 值 | 数值 |
|---|---|
| `TYPE_UNSPECIFIED` | 0 |
| `PERSON` | 1 |
| `ROBOT` | 2 |
| `OTHER` | 3 |

## `msgs/hunav_msgs/agent_behavior.proto`

包：`automsgs.msgs.hunav_msgs`。1 个消息、3 个枚举。

(msg-automsgs-msgs-hunav-msgs-agentbehavior)=
### AgentBehavior

完整名 `automsgs.msgs.hunav_msgs.AgentBehavior`；定义于 `msgs/hunav_msgs/agent_behavior.proto:22`。

Social / reaction profile for a HuNav-style pedestrian agent. Field numbers and enum values mirror robotics-upo/hunav_msgs AgentBehavior.msg so autosim ↔ Isaac wrappers stay wire-compatible with HuNavSim semantics.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `type` | `Type` | — | 行为类型枚举 † |
| 2 | `state` | [`State`](map.md#msg-automsgs-msgs-hunav-msgs-agentbehavior-state) | — | 行为状态 † |
| 3 | `configuration` | [`Configuration`](map.md#msg-automsgs-msgs-hunav-msgs-agentbehavior-configuration) | — | 配置编号 † |
| 4 | `duration` | `float` | — | 持续时长，秒 † |
| 5 | `once` | `bool` | — | 是否只触发一次 † |
| 6 | `vel` | `float` | — | 速度参数 † |
| 7 | `dist` | `float` | — | 距离参数 † |
| 8 | `social_force_factor` | `float` | — | 社会力权重 † |
| 9 | `goal_force_factor` | `float` | — | 目标力权重 † |
| 10 | `obstacle_force_factor` | `float` | — | 障碍力权重 † |
| 11 | `other_force_factor` | `float` | — | 其他力权重 † |

(msg-automsgs-msgs-hunav-msgs-agentbehavior-type)=
### 枚举 Type

完整名 `automsgs.msgs.hunav_msgs.AgentBehavior.Type`；定义于 `msgs/hunav_msgs/agent_behavior.proto:24`。

Behavior kinds (HuNavSim).

| 值 | 数值 |
|---|---|
| `TYPE_UNSPECIFIED` | 0 |
| `BEH_REGULAR` | 1 |
| `BEH_IMPASSIVE` | 2 |
| `BEH_SURPRISED` | 3 |
| `BEH_SCARED` | 4 |
| `BEH_CURIOUS` | 5 |
| `BEH_THREATENING` | 6 |

(msg-automsgs-msgs-hunav-msgs-agentbehavior-state)=
### 枚举 State

完整名 `automsgs.msgs.hunav_msgs.AgentBehavior.State`；定义于 `msgs/hunav_msgs/agent_behavior.proto:35`。

Behavior state machine.

| 值 | 数值 |
|---|---|
| `BEH_NO_ACTIVE` | 0 |
| `BEH_ACTIVE_1` | 1 |
| `BEH_ACTIVE_2` | 2 |

(msg-automsgs-msgs-hunav-msgs-agentbehavior-configuration)=
### 枚举 Configuration

完整名 `automsgs.msgs.hunav_msgs.AgentBehavior.Configuration`；定义于 `msgs/hunav_msgs/agent_behavior.proto:42`。

How SFM gains are sourced.

| 值 | 数值 |
|---|---|
| `BEH_CONF_DEFAULT` | 0 |
| `BEH_CONF_CUSTOM` | 1 |
| `BEH_CONF_RANDOM_NORMAL` | 2 |
| `BEH_CONF_RANDOM_UNIFORM` | 3 |

## `msgs/hunav_msgs/agents.proto`

包：`automsgs.msgs.hunav_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-hunav-msgs-agents)=
### Agents

完整名 `automsgs.msgs.hunav_msgs.Agents`；定义于 `msgs/hunav_msgs/agents.proto:23`。

Snapshot of all HuNav agents at one sim step (mirrors hunav_msgs/Agents.msg).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间 † |
| 2 | `agents` | [`Agent`](map.md#msg-automsgs-msgs-hunav-msgs-agent) | repeated | 智能体列表 † |

## `msgs/map_msgs/grid_cells.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-gridcells)=
### GridCells

完整名 `automsgs.msgs.map_msgs.GridCells`；定义于 `msgs/map_msgs/grid_cells.proto:23`。

An array of cells in a 2D grid

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `cell_width` | `float` | — | 单元宽，米 † |
| 3 | `cell_height` | `float` | — | 单元高，米 † |
| 4 | `cells` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | repeated | 单元中心点 † |

## `msgs/map_msgs/grid_map.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-gridmap)=
### GridMap

完整名 `automsgs.msgs.map_msgs.GridMap`；定义于 `msgs/map_msgs/grid_map.proto:22`。

多层栅格：同一 XY 网格上叠放多张浮点层，用于高程、法向、坡度等 2.5D 数据。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `info` | [`GridMapInfo`](map.md#msg-automsgs-msgs-map-msgs-gridmapinfo) | — | 网格几何 † |
| 2 | `layers` | `string` | repeated | 层名列表 † |
| 3 | `basic_layers` | `string` | repeated | 决定单元有效性的基础层 † |
| 4 | `data` | [`automsgs.msgs.std_msgs.Float32MultiArray`](basic.md#msg-automsgs-msgs-std-msgs-float32multiarray) | repeated | 每层一个 Float32MultiArray，顺序与 layers 对齐 † |
| 5 | `outer_start_index` | `uint32` | — | 子图在整图中的起始行索引 † |
| 6 | `inner_start_index` | `uint32` | — | 子图在整图中的起始列索引 † |

## `msgs/map_msgs/grid_map_info.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-gridmapinfo)=
### GridMapInfo

完整名 `automsgs.msgs.map_msgs.GridMapInfo`；定义于 `msgs/map_msgs/grid_map_info.proto:23`。

grid_map_msgs-compatible helpers

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `resolution` | `float` | — | 每格边长，米 † |
| 3 | `length_x` | `float` | — | x 方向长度，米 † |
| 4 | `length_y` | `float` | — | y 方向长度，米 † |
| 5 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 地图位姿 † |

## `msgs/map_msgs/map_meta_data.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-mapmetadata)=
### MapMetaData

完整名 `automsgs.msgs.map_msgs.MapMetaData`；定义于 `msgs/map_msgs/map_meta_data.proto:22`。

栅格几何：分辨率、尺寸与原点位姿。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_load_time` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 地图载入时间 † |
| 2 | `resolution` | `float` | — | 每格边长，米 † |
| 3 | `width` | `uint32` | — | 列数 † |
| 4 | `height` | `uint32` | — | 行数 † |
| 5 | `origin` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 栅格 (0,0) 单元左下角在地图坐标系中的位姿 † |

## `msgs/map_msgs/occupancy_grid.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-occupancygrid)=
### OccupancyGrid

完整名 `automsgs.msgs.map_msgs.OccupancyGrid`；定义于 `msgs/map_msgs/occupancy_grid.proto:24`。

Canonical OccupancyGrid lives in map_msgs. Official ROS places OccupancyGrid in nav_msgs; this repo consolidates on map_msgs.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 地图坐标系与时间戳 † |
| 2 | `info` | [`MapMetaData`](map.md#msg-automsgs-msgs-map-msgs-mapmetadata) | — | 分辨率、尺寸与原点 † |
| 3 | `data` | `sint32` | repeated | ROS nav_msgs/OccupancyGrid: int8[] data (-1 unknown, 0–100 occupancy). proto3 has no int8; packed sint32 is the signed cell array (same values as ROS int8[]). Unknown -1 is one byte on the wire. |

## `msgs/map_msgs/occupancy_grid_update.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-occupancygridupdate)=
### OccupancyGridUpdate

完整名 `automsgs.msgs.map_msgs.OccupancyGridUpdate`；定义于 `msgs/map_msgs/occupancy_grid_update.proto:22`。

Official map_msgs/OccupancyGridUpdate

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `x` | `int32` | — | 更新区左上角列号 † |
| 3 | `y` | `int32` | — | 更新区左上角行号 † |
| 4 | `width` | `uint32` | — | 更新区列数 † |
| 5 | `height` | `uint32` | — | 更新区行数 † |
| 6 | `data` | `sint32` | repeated | ROS map_msgs/OccupancyGridUpdate: int8[] data. Same encoding as OccupancyGrid. |

## `msgs/map_msgs/octomap.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-octomap)=
### Octomap

完整名 `automsgs.msgs.map_msgs.Octomap`；定义于 `msgs/map_msgs/octomap.proto:22`。

octomap_msgs-compatible helpers (kept for autonomy map tooling)

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `binary` | `bool` | — | 是否为二值八叉树 † |
| 3 | `id` | `string` | — | 地图标识 † |
| 4 | `resolution` | `double` | — | 体素边长，米 † |
| 5 | `data` | `int32` | repeated | 压缩后的八叉树数据 † |

## `msgs/map_msgs/octomap_with_pose.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-octomapwithpose)=
### OctomapWithPose

完整名 `automsgs.msgs.map_msgs.OctomapWithPose`；定义于 `msgs/map_msgs/octomap_with_pose.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `origin` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 八叉树原点位姿 † |
| 3 | `octomap` | [`Octomap`](map.md#msg-automsgs-msgs-map-msgs-octomap) | — | 八叉树数据 † |

## `msgs/map_msgs/point_cloud2_update.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-map-msgs-pointcloud2update)=
### PointCloud2Update

完整名 `automsgs.msgs.map_msgs.PointCloud2Update`；定义于 `msgs/map_msgs/point_cloud2_update.proto:23`。

Official map_msgs/PointCloud2Update

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `type` | `Type` | — | 更新类型：添加或删除 † |
| 3 | `points` | [`automsgs.msgs.sensor_msgs.PointCloud2`](sensor.md#msg-automsgs-msgs-sensor-msgs-pointcloud2) | — | 点云 † |

(msg-automsgs-msgs-map-msgs-pointcloud2update-type)=
### 枚举 Type

完整名 `automsgs.msgs.map_msgs.PointCloud2Update.Type`；定义于 `msgs/map_msgs/point_cloud2_update.proto:24`。

| 值 | 数值 |
|---|---|
| `ADD` | 0 |
| `DELETE` | 1 |

## `msgs/map_msgs/projected_map.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-projectedmap)=
### ProjectedMap

完整名 `automsgs.msgs.map_msgs.ProjectedMap`；定义于 `msgs/map_msgs/projected_map.proto:22`。

Official map_msgs/ProjectedMap

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map` | [`OccupancyGrid`](map.md#msg-automsgs-msgs-map-msgs-occupancygrid) | — | 投影得到的占据栅格 † |
| 2 | `min_z` | `double` | — | 投影高度下限，米 † |
| 3 | `max_z` | `double` | — | 投影高度上限，米 † |

## `msgs/map_msgs/projected_map_info.proto`

包：`automsgs.msgs.map_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-map-msgs-projectedmapinfo)=
### ProjectedMapInfo

完整名 `automsgs.msgs.map_msgs.ProjectedMapInfo`；定义于 `msgs/map_msgs/projected_map_info.proto:20`。

Official map_msgs/ProjectedMapInfo

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `frame_id` | `string` | — | 投影所在坐标系 † |
| 2 | `x` | `double` | — | 原点 x 坐标 † |
| 3 | `y` | `double` | — | 原点 y 坐标 † |
| 4 | `width` | `double` | — | 宽，米 † |
| 5 | `height` | `double` | — | 高，米 † |
| 6 | `min_z` | `double` | — | 高度下限，米 † |
| 7 | `max_z` | `double` | — | 高度上限，米 † |

## `msgs/nav_msgs/behavior_tree.proto`

包：`automsgs.msgs.nav_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-behaviortreestatuschange)=
### BehaviorTreeStatusChange

完整名 `automsgs.msgs.nav_msgs.BehaviorTreeStatusChange`；定义于 `msgs/nav_msgs/behavior_tree.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `timestamp` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | Internal behavior tree event timestamp (typically wall clock). |
| 2 | `node_name` | `string` | — | 行为树节点名 † |
| 3 | `previous_status` | `string` | — | IDLE, RUNNING, SUCCESS or FAILURE |
| 4 | `current_status` | `string` | — | 当前状态 † |

(msg-automsgs-msgs-nav-msgs-behaviortreelog)=
### BehaviorTreeLog

完整名 `automsgs.msgs.nav_msgs.BehaviorTreeLog`；定义于 `msgs/nav_msgs/behavior_tree.proto:30`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `timestamp` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | ROS time that this log message was sent. |
| 2 | `event_log` | [`BehaviorTreeStatusChange`](map.md#msg-automsgs-msgs-nav-msgs-behaviortreestatuschange) | repeated | 状态变化事件列表 † |

## `msgs/nav_msgs/collision_monitor_state.proto`

包：`automsgs.msgs.nav_msgs`。1 个消息、1 个枚举。

(msg-automsgs-msgs-nav-msgs-collisionmonitorstate)=
### CollisionMonitorState

完整名 `automsgs.msgs.nav_msgs.CollisionMonitorState`；定义于 `msgs/nav_msgs/collision_monitor_state.proto:19`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `action_type` | [`ActionType`](map.md#msg-automsgs-msgs-nav-msgs-collisionmonitorstate-actiontype) | — | 当前动作类型 † |
| 2 | `polygon_name` | `string` | — | 触发动作的多边形名 † |

(msg-automsgs-msgs-nav-msgs-collisionmonitorstate-actiontype)=
### 枚举 ActionType

完整名 `automsgs.msgs.nav_msgs.CollisionMonitorState.ActionType`；定义于 `msgs/nav_msgs/collision_monitor_state.proto:20`。

| 值 | 数值 |
|---|---|
| `DO_NOTHING` | 0 |
| `STOP` | 1 |
| `SLOWDOWN` | 2 |
| `APPROACH` | 3 |

## `msgs/nav_msgs/costmap.proto`

包：`automsgs.msgs.nav_msgs`。4 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-costmapmetadata)=
### CostmapMetaData

完整名 `automsgs.msgs.nav_msgs.CostmapMetaData`；定义于 `msgs/nav_msgs/costmap.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_load_time` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 地图载入时间 † |
| 2 | `update_time` | [`automsgs.msgs.builtin_interfaces.Time`](basic.md#msg-automsgs-msgs-builtin-interfaces-time) | — | 最近更新时间 † |
| 3 | `layer` | `string` | — | 层名 † |
| 4 | `resolution` | `float` | — | 每格边长，米 † |
| 5 | `size_x` | `uint32` | — | x 方向格数 † |
| 6 | `size_y` | `uint32` | — | y 方向格数 † |
| 7 | `origin` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 栅格原点位姿 † |

(msg-automsgs-msgs-nav-msgs-costmap)=
### Costmap

完整名 `automsgs.msgs.nav_msgs.Costmap`；定义于 `msgs/nav_msgs/costmap.proto:33`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `metadata` | [`CostmapMetaData`](map.md#msg-automsgs-msgs-nav-msgs-costmapmetadata) | — | 栅格元数据 † |
| 3 | `data` | `bytes` | — | 代价数组 † |

(msg-automsgs-msgs-nav-msgs-costmapupdate)=
### CostmapUpdate

完整名 `automsgs.msgs.nav_msgs.CostmapUpdate`；定义于 `msgs/nav_msgs/costmap.proto:39`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `x` | `uint32` | — | 更新区左上角列号 † |
| 3 | `y` | `uint32` | — | 更新区左上角行号 † |
| 4 | `size_x` | `uint32` | — | 更新区列数 † |
| 5 | `size_y` | `uint32` | — | 更新区行数 † |
| 6 | `data` | `bytes` | — | 更新后的代价 † |

(msg-automsgs-msgs-nav-msgs-costmapfilterinfo)=
### CostmapFilterInfo

完整名 `automsgs.msgs.nav_msgs.CostmapFilterInfo`；定义于 `msgs/nav_msgs/costmap.proto:48`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `type` | `uint32` | — | 过滤器类型 † |
| 3 | `filter_mask_topic` | `string` | — | 过滤掩码通道 † |
| 4 | `base` | `float` | — | 基准值 † |
| 5 | `multiplier` | `float` | — | 乘数 † |

## `msgs/nav_msgs/goals.proto`

包：`automsgs.msgs.nav_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-goals)=
### Goals

完整名 `automsgs.msgs.nav_msgs.Goals`；定义于 `msgs/nav_msgs/goals.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | This header will store the time at which the poses were computed (not to be confused with the stamps of the poses themselves) In the case that individual poses do not have their frame_id set or their timetamp set they will use the default value here. |
| 2 | `goals` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | An array of goals to for navigation to achieve. The goals should be executed in the order of the array. The header and stamp are intended to be used for computing the position of the goals. They may vary to support cases of goals that are moving with respect to the robot. |

## `msgs/nav_msgs/odometry.proto`

包：`automsgs.msgs.nav_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-odometry)=
### Odometry

完整名 `automsgs.msgs.nav_msgs.Odometry`；定义于 `msgs/nav_msgs/odometry.proto:28`。

This represents an estimate of a position and velocity in free space. The pose in this message should be specified in the coordinate frame given by header.frame_id. The twist in this message should be specified in the coordinate frame given by the child_frame_id.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Includes the frame id of the pose parent. |
| 2 | `child_frame_id` | `string` | — | Frame id the pose points to. The twist is in this coordinate frame. |
| 3 | `pose` | [`automsgs.msgs.geometry_msgs.PoseWithCovariance`](geometry.md#msg-automsgs-msgs-geometry-msgs-posewithcovariance) | — | Estimated pose that is typically relative to a fixed world frame. |
| 4 | `twist` | [`automsgs.msgs.geometry_msgs.TwistWithCovariance`](geometry.md#msg-automsgs-msgs-geometry-msgs-twistwithcovariance) | — | Estimated linear and angular velocity relative to child_frame_id. |

## `msgs/nav_msgs/particle.proto`

包：`automsgs.msgs.nav_msgs`。2 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-particle)=
### Particle

完整名 `automsgs.msgs.nav_msgs.Particle`；定义于 `msgs/nav_msgs/particle.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `pose` | [`automsgs.msgs.geometry_msgs.Pose`](geometry.md#msg-automsgs-msgs-geometry-msgs-pose) | — | 粒子位姿 † |
| 2 | `weight` | `double` | — | 粒子权重 † |

(msg-automsgs-msgs-nav-msgs-particlecloud)=
### ParticleCloud

完整名 `automsgs.msgs.nav_msgs.ParticleCloud`；定义于 `msgs/nav_msgs/particle.proto:27`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `particles` | [`Particle`](map.md#msg-automsgs-msgs-nav-msgs-particle) | repeated | 粒子列表 † |

## `msgs/nav_msgs/path.proto`

包：`automsgs.msgs.nav_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-path)=
### Path

完整名 `automsgs.msgs.nav_msgs.Path`；定义于 `msgs/nav_msgs/path.proto:23`。

An array of poses that represents a Path for a robot to follow.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | Indicates the frame_id of the path. |
| 2 | `poses` | [`automsgs.msgs.geometry_msgs.PoseStamped`](geometry.md#msg-automsgs-msgs-geometry-msgs-posestamped) | repeated | Array of poses to follow. |

## `msgs/nav_msgs/route.proto`

包：`automsgs.msgs.nav_msgs`。4 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-edgecost)=
### EdgeCost

完整名 `automsgs.msgs.nav_msgs.EdgeCost`；定义于 `msgs/nav_msgs/route.proto:22`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `edgeid` | `uint32` | — | 边标识 † |
| 2 | `cost` | `float` | — | 边代价 † |

(msg-automsgs-msgs-nav-msgs-routenode)=
### RouteNode

完整名 `automsgs.msgs.nav_msgs.RouteNode`；定义于 `msgs/nav_msgs/route.proto:27`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `nodeid` | `uint32` | — | 节点标识 † |
| 2 | `position` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 节点位置 † |

(msg-automsgs-msgs-nav-msgs-routeedge)=
### RouteEdge

完整名 `automsgs.msgs.nav_msgs.RouteEdge`；定义于 `msgs/nav_msgs/route.proto:32`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `edgeid` | `uint32` | — | 边标识 † |
| 2 | `start` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 起点节点 † |
| 3 | `end` | [`automsgs.msgs.geometry_msgs.Point`](geometry.md#msg-automsgs-msgs-geometry-msgs-point) | — | 终点节点 † |

(msg-automsgs-msgs-nav-msgs-route)=
### Route

完整名 `automsgs.msgs.nav_msgs.Route`；定义于 `msgs/nav_msgs/route.proto:38`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `route_cost` | `float` | — | 整条路线代价 † |
| 3 | `nodes` | [`RouteNode`](map.md#msg-automsgs-msgs-nav-msgs-routenode) | repeated | 节点列表 † |
| 4 | `edges` | [`RouteEdge`](map.md#msg-automsgs-msgs-nav-msgs-routeedge) | repeated | 边列表 † |

## `msgs/nav_msgs/speed_limit.proto`

包：`automsgs.msgs.nav_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-speedlimit)=
### SpeedLimit

完整名 `automsgs.msgs.nav_msgs.SpeedLimit`；定义于 `msgs/nav_msgs/speed_limit.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `percentage` | `bool` | — | true: percentage of max speed; false: absolute m/s |
| 3 | `speed_limit` | `double` | — | 0.0 means no limit |

## `msgs/nav_msgs/voxel_grid.proto`

包：`automsgs.msgs.nav_msgs`。1 个消息、0 个枚举。

(msg-automsgs-msgs-nav-msgs-voxelgrid)=
### VoxelGrid

完整名 `automsgs.msgs.nav_msgs.VoxelGrid`；定义于 `msgs/nav_msgs/voxel_grid.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `header` | [`automsgs.msgs.std_msgs.Header`](basic.md#msg-automsgs-msgs-std-msgs-header) | — | 时间与坐标系 † |
| 2 | `data` | `uint32` | repeated | 体素数据 † |
| 3 | `origin` | [`automsgs.msgs.geometry_msgs.Point32`](geometry.md#msg-automsgs-msgs-geometry-msgs-point32) | — | 网格原点 † |
| 4 | `resolutions` | [`automsgs.msgs.geometry_msgs.Vector3`](geometry.md#msg-automsgs-msgs-geometry-msgs-vector3) | — | 三轴分辨率 † |
| 5 | `size_x` | `uint32` | — | x 方向体素数 † |
| 6 | `size_y` | `uint32` | — | y 方向体素数 † |
| 7 | `size_z` | `uint32` | — | z 方向体素数 † |

## 小结

本页共 32 个消息、6 个枚举（24 个枚举值）、142 个字段；17 个字段在 proto 里有注释，另有 125 个字段的说明来自 notes 登记，合计 142 个有说明，占 100%。

## 延伸阅读

- 生成规则与阅读约定：[字段参考索引](index.md)
- 版本演进与兼容规则：[消息模型与版本演进](../03_schema.md)
- 通道与服务怎么用：[使用指南](../04_usage.md)
