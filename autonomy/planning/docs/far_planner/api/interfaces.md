# 接口

[概述](../README.md) · [命名](../guide/naming.md) · [架构](../guide/architecture.md) · [算法](../guide/algorithm.md) · [数据流](../guide/dataflow.md) · [使用](../guide/usage.md) · [对齐](../alignment.md)

本页记录对外契约。通道默认名见 [命名与目录](../guide/naming.md)。

## 插件

`FarPlanner` 实现 `common::GlobalPlanner`，由 PlannerServer 按 `far_planner` 加载。

| 方法 | 作用 |
| --- | --- |
| `Configure` / 构造函数 | 安装 Costmap 或 `MapViewSource`，创建 `FarRoutePlanner` |
| `CreatePlan` | 生成 `nav_msgs/Path` |
| `QueryRoute` | 返回 `FarRoute` 与证据；`evidence_only` 不生成路径 |
| `StartObservation` | 透传 PlannerServer 的 Autolink node，订阅点云、odom、控制命令，并打开发布器 |
| `ResetGraph` / `SetStopUpdate` / `SetAttemptable` / `ImportGraph` | 原版控制接口的 native 入口 |
| `SharedRoutePlanner` | 供探索任务复用同一份图 |
| `SetMapViewSource` | 替换不可变地图源，并使进行中的请求失效 |
| `SetCostmapReadMetadata` | 写入后续 Costmap 读取附带的观测证据 |
| `LatestMapView` / `LastRoute` | 读取最近一次通过版本核对的地图或成功路径 |

`ReadPlannerSettings` 读取 proto 中已接线的字段，定义于 `options.hpp`。未给出的 optional 字段使用 `PlannerSettings` 默认值。`MakeRouteOptions` 把插件设置写成 `RoutePlannerOptions`。

## 会话

`FarRoutePlanner` 是图的唯一所有者。

| 方法 | 作用 |
| --- | --- |
| `Update(map)` | 用 odom 或地图中心更新图 |
| `Update(map, robot, robot_z)` | 用给定机器人位姿更新图 |
| `CreateRoute` | 搜索并编码路径 |
| `GraphSnapshot` / `SharedGraph` | 读取 `geometry_msgs/Graph` 快照 |
| `PolygonSnapshot` / `SharedPolygons` | 读取轮廓 `visualization_msgs/PolygonArray` |
| `Evidence` | 读取 `GetPlan::GraphEvidence` |
| `FeedOdom` | 注入 `nav_msgs/Odometry`，供无通道部署使用 |
| `scan_handler()` | 注入 `geometry_msgs/Point` 或点云 |
| `SetAllowUnknown` | 控制 occupancy 回退是否把未知格当作可通行 |
| `RecordTraversal` | 按已走路径连续更新图 |
| `StartObservation` | 在 PlannerServer node 上订阅并发布 |
| `Metrics` / `ObservationRevision` | 读取会话计数与观测版本 |
| `CountEdges` | 统计编码图中的无向边数 |

### `FarRoute`

| 字段 | 含义 |
| --- | --- |
| `success` | 得到不少于两个路径点 |
| `path` / `length` | `nav_msgs/Path` 折线及其长度 |
| `goal_adjusted` / `goal_pose` | 目标是否被重投影，以及实际终点 |
| `attempted` | 未进入 free-nav，或搜索失败后的尝试路径 |
| `used_momentum` | 本次是否复用上一条路径 |
| `reach_goal` | 机器人是否进入 FAR 到达距离 |
| `canceled` | 查询在提交前被取消 |
| `evidence` | `GetPlan::GraphEvidence`，与路径同时复制 |
| `map_epoch` / `geometry_revision` / `observation_revision` | 本次查询使用的地图与观测版本 |
| `execution_verified` | 固定为 `false` |

## 配置

`ReadPlannerSettings` 当前接线的 proto 字段：

| 字段 | 默认值 | 作用 |
| --- | --- | --- |
| `maximum_cells` | `2000000` | Costmap 读取容量 |
| `horizontal_margin` | `0.05` | 写入 `SafetyOptions` |
| `vertical_margin` | `0.05` | 写入 `SafetyOptions` |
| `max_floor_step` | `0.08` | 写入 `SafetyOptions` |
| `robot_height` | `0.60` | 写入 `SafetyOptions.robot_height` |
| `costmap_footprint_inflated` | `false` | Costmap 是否已按足迹膨胀 |
| `goal_adjust_radius` | `2.0` | 目标重投影半径 |
| `momentum_threshold` | `3` | 路径动量复用次数 |
| `allow_unknown` | `false` | occupancy 回退是否允许未知格 |
| `robot_dim` | `0.8` | FAR 机器人直径 |
| `sensor_range` | `30.0` | 传感器范围 |
| `ceil_height` | `2.5` | 写入 `SchedulerOptions.floor_height` |
| `is_static_env` | `true` | 静态环境时跳过扫描与局部地形 |
| `is_pub_boundary` | `false` | 是否发布局部导航边界 |
| `voxel_dim` | `0.15` | 点云体素与轮廓图像分辨率 |
| `terrain_range` | `15.0` | 周围地形裁剪范围，且不超过 `sensor_range` |
| `is_multi_layer` | `false` | 目标是否保留跨楼层高度 |
| `converge_dist` | `0.5` | 到达判定距离 |
| `momentum_distance` | `0` | 路径动量复用距离；`0` 时取 `robot_dim / 2` |
| `world_frame` | 空 | 空则使用 Costmap / 地图坐标系 |
| 通道字段 | 见命名页 | 空字符串关闭对应订阅或发布 |

`FarRoutePlanner(safety)` 在 `robot_diameter=0` 时按 `max(0.2, 2 * robot_radius)` 推导尺寸。插件路径使用显式 `robot_dim`。

下列 proto 字段仍保留，当前不驱动 `SchedulerOptions`：

`maximum_nodes`、`edge_confirmation_votes`、`momentum_distance`、`edge_deletion_votes`、`terrain_corridor_radius`、`dynamic_near_distance`、`dynamic_wide_distance`、`maximum_connections`、`topology_filter`、`use_image_contours`。

FAR 投票、近邻半径和轮廓参数使用原版默认值：`connect_votes_size=10`、`clear_dumper_thred=4`。

## 服务与可视化

| 接口 | 名称 | 说明 |
| --- | --- | --- |
| service | `/get_plan` | `automsgs::srvs::GetPlan`，由 `RouteProtocol` 编解码 |
| action | `/compute_path_to_pose` | `planner_id` 为 `far_planner` 时走同一份图 |
| 输出 | `/far_planner/visibility_graph` | `PlannerVisualizer` 发布图 MarkerArray |
| 输出 | `robot_vgraph_channel` | 可选发布 `GraphMessenger` 编码图 |
| 输出 | `boundary_channel` | `is_pub_boundary=true` 时发布局部导航边界 |

路径与证据在同一次 `QueryRoute` 中生成。服务不读取另一次请求留下的 `LastRoute()`。
