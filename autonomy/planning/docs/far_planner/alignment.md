# 与原版 FAR 的对齐

[概述](README.md) · [命名](guide/naming.md) · [架构](guide/architecture.md) · [算法](guide/algorithm.md) · [数据流](guide/dataflow.md) · [接口](api/interfaces.md) · [使用](guide/usage.md)

参考实现为 CMU FAR：`ContourDetector`、`ContourGraph`、`DynamicGraph`、`GraphPlanner`、`MapHandler`、`ScanHandler`、`GraphMsger` 与原版调度循环。

native 移植保留上述模块与 `UpdateGraph` / `Plan` 步骤，去掉 ROS 节点。坐标系变换走 `autonomy::transform::Buffer`。

## 模块对照

| 原版模块 | native 位置 | 状态 |
| --- | --- | --- |
| 原版调度循环 | `scheduler/scheduler.*` | 主循环与规划回调改为 `UpdateGraph` / `Plan` |
| `MapHandler` | `perception/map_handler.*` | 保留原版网格与高度调整 |
| `ScanHandler` | `perception/scan_handler.*` | 保留扫描栅格与动态障碍提取 |
| `ContourDetector` | `contour/contour_detector.*` | 保留地形图与轮廓提取 |
| `ContourGraph` | `contour/contour_graph.*` | 保留轮廓匹配与全局轮廓 |
| `DynamicGraph` | `graph/dynamic_graph.*` | 保留投票、近远集、节点老化 |
| `GraphPlanner` | `planning/graph_planner.*` | 保留目标接入、可通行性与 `PlanPathToGoal` |
| `TerrainPlanner` | `perception/terrain_planner.*` | 保留地形连通查询 |
| `GraphMsger` | `graph/graph_messenger.*`（`GraphMessenger`） | 编码为 `geometry_msgs/Graph` |
| `DPVisualizer` | `visualizer/dp_visualizer.*` | 去掉 ROS 发布 |
| `FARUtil` | `common/planner_context.*` | 改名为 `PlannerContext`，只保留阈值、位姿与工作点云 |
| `GraphUpdater` / `EdgeAdmission` | 已移除 | 不再作为 native 图维护层 |

## native 适配

| 原版依赖 | native 替换 |
| --- | --- |
| `/terrain_cloud` 等 ROS 话题 | Autolink 通道，默认原版话题名 |
| `/odom_world` | 默认 `/odom`；无样本时用请求位姿 |
| TF 变换 | 点云、odom、目标坐标系不一致时变换到 `world_frame` |
| `/goal_point` | PlannerServer `CreatePlan` / `QueryRoute` / `/get_plan` |
| `/way_point` 下一航点 | `RouteEncoder` 输出完整折线 |
| `/navigation_boundary` | `is_pub_boundary=true` 时由 `BoundaryPublisher` 发布 |
| RViz | `PlannerVisualizer` MarkerArray |
| ROS 消息 | `automsgs`：`Point` / `Odometry` / `Path` / `Graph` / `PolygonArray` / `PolygonStamped` / `GetPlan::GraphEvidence` |
| 进程内单实例静态量 | `StaticSnapshot` 支持多实例切换 |
| 无 occupancy 输入 | 未收到地形云时，`TerrainIngress` 将 Costmap 转为强度编码云 |

原版 `/joy`、`/far_reach_goal_status`、耗时话题、调试云，以及 `graph_decoder` 的 `.vgh` 文件读写，不在 native 规划插件内实现。到达判定保留在 `FarRoute::reach_goal`。

## native 契约

1. `CreatePlan` 返回完整路径，因为 PlannerServer 需要折线。
2. 未收到 `/terrain_cloud` 时，输入回退为 occupancy 转换云。
3. 图搜索由规划请求触发；地图就绪后，点云与 odom 回调会立即刷新可见图。
4. `is_static_env` 默认 `true`，与原版 yaml 一致。
5. RGB-D 不是原版 FAR 输入，不作为 surround terrain。
6. 二维路线不认证三维执行。
