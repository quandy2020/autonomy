# 命名与目录

[概述](../README.md) · [架构](architecture.md) · [算法](algorithm.md) · [数据流](dataflow.md) · [接口](../api/interfaces.md) · [使用](usage.md) · [对齐](../alignment.md)

源码按 FAR 层次放在 `autonomy/planning/planner/far_planner/`。对外头文件留在该目录根部，内部模块进入子目录。文档位于 `autonomy/planning/docs/far_planner/`。

## 目录

```text
planner/far_planner/
  planner.hpp/cpp                  插件入口 FarPlanner
  options.hpp/cpp                  PlannerSettings 与 RoutePlannerOptions
  metrics.hpp                      会话指标 PlannerMetrics
  route_planner.hpp/cpp            FarRoutePlanner 与 FarRoute
  route_protocol.hpp/cpp           GetPlan 证据编解码 RouteProtocol
  constants.hpp                    与原版 yaml 对齐的 native 默认值

  perception/                      地形、扫描、Costmap、Autolink I/O
  contour/                         轮廓提取与轮廓图
  graph/                           动态可见图、图交换、运行时隔离
  planning/                        路径搜索与 native 路径编码
  scheduler/                       算法调度
  visualizer/                      Autoviz 图标记与原版 DP 可视化
  common/                          点、节点、栅格、几何与点云操作
```

## 文件清单

### 根目录

| 文件 | 类型 |
| --- | --- |
| `planner.hpp/cpp` | `FarPlanner` |
| `options.hpp/cpp` | `PlannerSettings`、`RoutePlannerOptions`、`ReadPlannerSettings`、`MakeRouteOptions` |
| `metrics.hpp` | `PlannerMetrics` |
| `route_planner.hpp/cpp` | `FarRoute`、`FarRoutePlanner` |
| `route_protocol.hpp/cpp` | `RouteProtocol` |
| `constants.hpp` | 默认半径、动量次数、通道名 |

### `perception/`

| 文件 | 类型 |
| --- | --- |
| `map_handler.hpp/cpp` | `MapHandler` |
| `map_handler_params.hpp/cpp` | `MapHandlerParams` |
| `scan_handler.hpp/cpp` | `ScanHandler` |
| `scan_handler_params.hpp/cpp` | `ScanHandlerParams` |
| `scan_handler_options.hpp` | `ScanHandlerOptions` |
| `scan_handler_adapter.hpp/cpp` | `ScanHandlerAdapter` |
| `odometry_adapter.hpp/cpp` | `OdometryAdapter` |
| `command_adapter.hpp/cpp` | `CommandAdapter` |
| `command_options.hpp` | `CommandOptions` |
| `command_handlers.hpp` | `CommandHandlers` |
| `graph_publisher.hpp/cpp` | `GraphPublisher` |
| `boundary_publisher.hpp/cpp` | `BoundaryPublisher` |
| `costmap_reader.hpp/cpp` | `CostmapReader` |
| `costmap_read_metadata.hpp` | `CostmapReadMetadata` |
| `terrain_ingress.hpp/cpp` | `TerrainIngress` |
| `terrain_ingress_options.hpp` | `TerrainIngressOptions` |
| `terrain_planner.hpp/cpp` | `TerrainPlanner` |
| `terrain_planner_params.hpp/cpp` | `TerrainPlannerParams` |
| `terrain_node.hpp/cpp` | `TerrainNode` |

### `contour/`、`graph/`、`planning/`、`scheduler/`、`visualizer/`

| 目录 | 文件 | 类型 |
| --- | --- | --- |
| `contour/` | `contour_detector.hpp/cpp` | `ContourDetector` |
| `contour/` | `contour_detect_params.hpp/cpp` | `ContourDetectParams` |
| `contour/` | `contour_graph.hpp/cpp` | `ContourGraph` |
| `graph/` | `dynamic_graph.hpp/cpp` | `DynamicGraph` |
| `graph/` | `graph_messenger.hpp/cpp` | `GraphMessenger` |
| `graph/` | `parameter_handler.hpp/cpp` | `ParameterHandler` |
| `graph/` | `static_snapshot.hpp/cpp` | `StaticSnapshot` |
| `graph/` | `update_statistics.hpp/cpp` | `GraphUpdateStatistics` |
| `planning/` | `graph_planner.hpp/cpp` | `GraphPlanner` |
| `planning/` | `graph_planner_params.hpp/cpp` | `GraphPlannerParams` |
| `planning/` | `plan_output.hpp` | `PlanOutput` |
| `planning/` | `route_encoder.hpp/cpp` | `RouteEncoder` |
| `scheduler/` | `scheduler.hpp/cpp` | `Scheduler`、`RuntimeGuard` |
| `scheduler/` | `scheduler_options.hpp` | `SchedulerOptions` |
| `visualizer/` | `planner_visualizer.hpp/cpp` | `PlannerVisualizer` |
| `visualizer/` | `dp_visualizer.hpp/cpp` | `DPVisualizer` |

### `common/`

| 文件 | 类型 |
| --- | --- |
| `point.hpp/cpp` | `Point3D` |
| `navigation_node.hpp/cpp` | `NavigationNode` |
| `contour_node.hpp/cpp` | `ContourNode` |
| `polygon.hpp/cpp` | `Polygon` |
| `grid.hpp/cpp` | 栅格模板 |
| `geometry.hpp/cpp` | `Geometry` |
| `cloud_operations.hpp/cpp` | `CloudOperations` |
| `cloud_convert.hpp/cpp` | `CloudConvert` |
| `surface_direction.hpp/cpp` | `SurfaceDirection` |
| `node_query.hpp/cpp` | `NodeQuery` |
| `planner_context.hpp/cpp` | `PlannerContext` |
| `lidar_model.hpp/cpp` | `LidarModel` |
| `time_measure.hpp/cpp` | `TimeMeasure` |

## 命名规则

| 类别 | 规则 | 示例 |
| --- | --- | --- |
| 目录、文件 | `snake_case`；文件名不重复目录前缀 | `scheduler.hpp`、`terrain_ingress.cpp` |
| 类型、类 | `PascalCase` | `FarPlanner`、`Scheduler`、`ContourDetector`、`GraphPlanner` |
| 方法 | `PascalCase` | `IndexToSubscript`、`UpdateGraph` |
| 变量、字段 | `snake_case`；布尔量 `is_` 前缀；私有成员以下划线结尾 | `robot_position`、`is_debug`、`mutex_` |
| 常量 | `k` 前缀 | `kDefaultRobotDim`、`kEpsilon` |
| 命名空间 | `autonomy::planning::planner::far_planner` | 与插件注册名 `far_planner` 对应 |
| proto | `FarPlannerOptions` | `autonomy/planning/proto/far_planner.proto` |
| 参数文件 | 模块名 + `_params.hpp` 或 `_options.hpp` | `scheduler_options.hpp`、`graph_planner_params.hpp` |

补充约定：

- 每个头文件只定义一个对外类。`options.hpp` 与 `route_planner.hpp` 按会话边界合并相关类型。
- `PlannerSettings`、`RoutePlannerOptions`、`SchedulerOptions` 以及通道选项使用 `struct` 公开字段。
- 原版 FAR 类名保持不变：`MapHandler`、`ScanHandler`、`ContourDetector`、`ContourGraph`、`DynamicGraph`、`GraphPlanner`、`DPVisualizer`。原版 `GraphMsger` 对应 `GraphMessenger`。调度类为 `Scheduler`，位于 `scheduler/`。
- native 适配类型使用职责名：`FarPlanner`、`FarRoutePlanner`、`FarRoute`、`ScanHandlerAdapter`、`OdometryAdapter`、`CommandAdapter`、`GraphPublisher`、`BoundaryPublisher`、`TerrainIngress`、`RouteProtocol`、`RouteEncoder`。
- `perception/` 文件名不含 `far`。
- `common/`、`contour/`、`graph/` 中每个模块同时提供 `.hpp` 与 `.cpp`。
- `Point3D` 使用私有字段与访问器：`x()`、`set_x()`、`PlanarNorm()`。
- 平面位姿写 `autonomy::navigation::Pose2d`。容器直接写 `std::vector`、`std::unordered_set`、`std::unordered_map`。

## 类型与依赖

| 类别 | 约定 |
| --- | --- |
| 消息 | 复用 `automsgs`：`geometry_msgs/Point`、`nav_msgs/Odometry`、`nav_msgs/Path`、`geometry_msgs/Graph`、`visualization_msgs/PolygonArray`、`geometry_msgs/PolygonStamped`、`GetPlan::GraphEvidence` |
| 证据别名 | `FarMapEvidence` 即 `GetPlan::GraphEvidence` |
| 数学 | 复用 `autonomy/common/math`：`Vec2d`、`LineSegment2d`、`Polygon2d`、`Clamp`、`SignOfNumber`、`CrossProd`、`SO3` |
| 智能指针 | `Polygon`、`ContourNode`、`NavigationNode`、`ContourDetector`、`ContourGraph`、`ContourDetectParams`、`DynamicGraph`、`GraphMessenger`、`ParameterHandler` 使用 `AUTONOMY_SMART_PTR_DEFINITIONS` |

`Geometry` 将 `Point3D` 或 OpenCV 点转换后调用 `common/math`，不重写距离、点在多边形内、clamp 或符号函数。无状态辅助能力收进 `Geometry`、`CloudOperations`、`CloudConvert`、`SurfaceDirection`、`NodeQuery`；当前上下文由 `PlannerContext::Active()` 选择。

## 对外头文件

下列路径保持稳定，供 PlannerServer、TARE 与探索任务引用：

| 头文件 | 用途 |
| --- | --- |
| `planner/far_planner/planner.hpp` | `GlobalPlanner` 插件 |
| `planner/far_planner/route_planner.hpp` | 共享会话 `FarRoutePlanner` |
| `planner/far_planner/route_protocol.hpp` | `/get_plan` 编解码 |
| `planner/far_planner/visualizer/planner_visualizer.hpp` | 图可视化 |

内部头文件使用完整路径：

```cpp
#include "autonomy/planning/planner/far_planner/scheduler/scheduler.hpp"
#include "autonomy/planning/planner/far_planner/graph/dynamic_graph.hpp"
```

## 通道命名

通道默认使用原版 FAR 话题名。显式设为空字符串时不订阅、不发布。

| 配置项 | 默认通道 | 消息 | 方向 |
| --- | --- | --- | --- |
| `terrain_cloud_channel` | `/terrain_cloud` | `sensor_msgs/PointCloud2` | 订阅 |
| `scan_cloud_channel` | `/scan_cloud` | `sensor_msgs/PointCloud2` | 订阅 |
| `local_terrain_cloud_channel` | `/terrain_local_cloud` | `sensor_msgs/PointCloud2` | 订阅 |
| `rgbd_cloud_channel` | 空 | `sensor_msgs/PointCloud2` | 保留字段，原版 FAR 不消费 |
| `odom_channel` | `/odom` | `nav_msgs/Odometry` | 订阅 |
| `decoded_graph_channel` | `/decoded_vgraph` | `geometry_msgs/Graph` | 订阅 |
| `robot_vgraph_channel` | `/robot_vgraph` | `geometry_msgs/Graph` | 发布 |
| `reset_graph_channel` | `/reset_visibility_graph` | `std_msgs/Empty` | 订阅 |
| `update_graph_channel` | `/update_visibility_graph` | `std_msgs/Bool` | 订阅 |
| `attemptable_channel` | `/planning_attemptable` | `std_msgs/Bool` | 订阅 |
| `boundary_channel` | `/navigation_boundary` | `geometry_msgs/PolygonStamped` | 发布 |

`is_pub_boundary` 默认 `false`，与原版 yaml 一致。为 `true` 且 `boundary_channel` 非空时，由 `BoundaryPublisher` 发布局部导航边界。

服务名保持 `/get_plan`，定义于 `route_protocol.hpp` 的 `kGetPlanServiceName`。图 MarkerArray 由 PlannerServer 发布到 `/far_planner/visibility_graph`。
