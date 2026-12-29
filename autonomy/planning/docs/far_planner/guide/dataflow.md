# 数据流

[概述](../README.md) · [命名](naming.md) · [架构](architecture.md) · [算法](algorithm.md) · [接口](../api/interfaces.md) · [使用](usage.md) · [对齐](../alignment.md)

一次规划请求经过地图读取、感知接入、图更新、路径搜索和路径提交。图快照与路径证据来自同一次会话状态。轮廓、可见图与搜索的算法步骤见 [算法流程](algorithm.md)。

## 总览

```mermaid
sequenceDiagram
  participant Server as PlannerServer
  participant Plugin as FarPlanner
  participant Session as FarRoutePlanner
  participant Scheduler as Scheduler
  participant Enc as RouteEncoder

  Server->>Plugin: CreatePlan / QueryRoute
  Plugin->>Plugin: 读取 MapReadView
  Plugin->>Session: Update(map, start)
  Session->>Session: IngestPerception
  Session->>Scheduler: IngestOdom / Scan / Terrain
  Session->>Scheduler: UpdateGraph
  Session->>Session: PublishSnapshot
  Plugin->>Session: CreateRoute(start, goal)
  Session->>Scheduler: SetGoal / Plan
  Session->>Enc: RouteEncoder::Encode
  Enc-->>Plugin: FarRoute
  Plugin-->>Server: Path
```

## 1. 地图与位姿

`FarPlanner::QueryRoute` 从 `MapViewSource` 或 `CostmapReader` 取得 `MapReadView`。start / goal 若与地图 `frame_id` 不一致，先变换到地图坐标系。

位姿来源按优先级：

1. 规划请求中的 start / goal，含高度。
2. `odom_channel` 或 `FeedOdom` 写入的最新 odom；坐标系不一致时变换到 `map`。
3. 仅刷新证据且没有机器人位姿时，使用地图中心；若已有 odom 样本，则改用该样本。

高度有限且绝对值大于 `1e-4` 时使用测量值，否则回退到 `vehicle_height`。

## 2. 感知接入

`FarRoutePlanner::IngestPerception` 按原版回调顺序写入 `Scheduler`：

1. `IngestOdom`：机器人位置与航向。
2. `IngestScanCloud`：当前扫描。`is_static_env=true` 时该步直接返回。
3. `IngestLocalTerrainCloud`：局部地形。静态环境下同样跳过。
4. `IngestTerrainCloud`：周围地形云。

周围地形云的选择：

| 条件 | 输入 |
| --- | --- |
| 已收到 `/terrain_cloud` | 直接使用该点云；缺少 `intensity` 字段的样本丢弃，必要时变换到地图坐标系 |
| 否则 | `TerrainIngress` 将 occupancy 栅格转为强度编码云，并叠加注入点 |

occupancy 回退会按配置占据地图边界，使 FAR 在无激光雷达的地图上仍能初始化轮廓。

`map_epoch` 变化或 overlay 变化时，会话调用 `ResetEnvironmentAndGraph`，再重新接入当前观测。

地图就绪后，odom、扫描和地形回调在接入后立即 `UpdateGraph`，并递增 `observation_revision`。

## 3. 图更新

`Scheduler::UpdateGraph` 对应原版 `MainLoopCallBack`。算法步骤见 [算法流程](algorithm.md)：

1. 用当前机器人位置更新 odom 节点。
2. `ContourDetector` 由周围障碍云提取轮廓。
3. `ContourGraph` 更新轮廓图，并用 `MapHandler` 调整高度。
4. `DynamicGraph` 更新近邻集，匹配轮廓与导航图，提取新顶点并更新导航图。
5. 提取全局轮廓，刷新 `GraphPlanner` 与 `GraphMessenger`。

随后 `FarRoutePlanner` 把导航图复制为 `geometry_msgs/Graph`，轮廓复制为 `visualization_msgs/PolygonArray`。`map_epoch`、`geometry_revision` 与观测证据由 `GetPlan::GraphEvidence` 单独保存。

| 条件 | 发布 |
| --- | --- |
| `robot_vgraph_channel` 非空 | `GraphPublisher` 发布编码图 |
| `is_pub_boundary=true` 且 `boundary_channel` 非空 | `BoundaryPublisher` 发布局部导航边界 |

`is_stop_update` 为真时，图更新仍运行，但不提取新顶点。

## 4. 路径搜索

`CreateRoute` 在会话锁内执行：

1. 用 start 再次接入 odom 并更新图。
2. `SetGoal` 写入目标。
3. `Scheduler::Plan` 对应原版 `PlanningCallBack`：目标地形重估、目标接入可见图、可通行性更新、`PlanPathToGoal`。逐步说明见 [算法流程](algorithm.md)。
4. `RouteEncoder` 将节点路径写成从 start 到调整后目标的折线。

`command_is_free_nav_` 初始为 `false`，与原版一致。`SetAttemptable(true)` 进入 attemptable；`false` 进入 free-nav。

搜索失败时，`FarRoute::success` 为 `false`。若规划器给出 attempted 结果，`attempted` 为真。到达判定写入 `FarRoute::reach_goal`。

## 5. 提交与证据

`FarPlanner` 在提交前核对：

- 配置版本未变化
- `map_epoch`、`geometry_revision` 与当前地图一致
- 观测 cut、baseline、recovery generation 与本次读取一致
- `observation_revision` 与本次 `CreateRoute` 结束时的会话版本一致

`evidence_only` 只刷新地图与图证据，不生成路径。`CreatePlan` 将成功的 `FarRoute` 编码为 `nav_msgs/Path`。

## 控制命令

配置对应通道后，下列命令进入同一会话锁：

| 命令 | 会话方法 | 原版语义 |
| --- | --- | --- |
| reset | `ResetGraph` | 清空环境与可见图 |
| update | `SetStopUpdate` | `true` 表示允许更新 |
| attemptable | `SetAttemptable` | 切换 attemptable / free-nav |
| decoded graph | `ImportGraph` | 合并外部可见图 |
