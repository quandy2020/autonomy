# FAR planner 工程化重构说明

## 1. 分层与 Apollo 风格

当前 far_planner 采用与 Apollo planning 类似的分层方式：

| 层 | 入口 | 责任 |
| --- | --- | --- |
| 插件契约 | `FarPlanner` / `GlobalPlanner` | 配置校验、状态码、请求版本、快照提交 |
| 查询层 | `GraphPlanner::PathToGoal` | 起点锚定、目标重投影、momentum、A*、凹点省略、attempted/fallback |
| 图维护 | `GraphUpdater` | 有序更新流水线：多边形、节点、曲面、边、投票、TopTwo |
| 边策略 | `EdgeAdmission` | 几何、轮廓、地形、投票的唯一准入策略 |
| 观测层 | `MapHandler` / `ScanHandler` | Costmap 快照、PointCloud2、TF、SCAN/OBS/RAY |
| 证据层 | `FarMapEvidence` | epoch、geometry revision、source prefix、recovery baseline |

核心原则和 Apollo 的 planning 组件一致：插件只依赖抽象契约；选项集中在一个
`...Options` 结构；状态码显式返回；更新与查询分离；所有共享对象通过不可变
快照或 COW 图发布；不在 core 中引入 ROS 类型。

本轮补齐的文件注释：`native_far_planner_test.cpp` 和 `planner_visualizer.cpp`
增加 `@file` 说明；far_planner 目录下所有 `.hpp/.cpp` 现在都有文件级注释。

## 2. automsgs / autolink / autonomy/common 复用

| 现有设施 | FAR 中的使用 |
| --- | --- |
| `autonomy::navigation::{Pose2d, Path, TaskSafetyOptions, GridMap, GeometrySafety, ReachabilityField}` | 所有二维位姿、安全校验、栅格回退；不重复定义导航几何 |
| `autonomy::perception::MapReadView` / `MapReader` | 版本化地图、脏区、height/volume 证据 |
| `autolink` 插件、Reader/Writer、Service | `FarPlanner` 插件注册、PointCloud2 订阅、`/get_plan` 服务 |
| `automsgs::srvs::GetPlan` | 请求 id、状态、路径、回退标志和 graph evidence；不新增 RPC 消息 |
| `automsgs::msgs::geometry_msgs` / `nav_msgs` / `visualization_msgs` | `PoseStamped`、`Path`、`MarkerArray` 可视化 |
| `autonomy/common/math` 的几何语义 | 自研 FAR 热路径保持 allocation-free；公共 AABB/多边形接口作为语义对照，不引入逐边临时对象 |

没有修改 CMake；新增实现遵循现有目录和 GLOB 规则。消息字段优先复用
`GetPlan`，只在该服务确实缺少字段时扩展原有 proto，而不是新建一套 FAR 私有
消息。

## 3. 代码收敛与热路径

本轮完成的收敛/优化：

1. `ContourGraph::Build` 先按 `contour_id` 分组节点，再对每个轮廓排序。
   旧实现对每个轮廓扫描整张图，复杂度为 `O(polygons * nodes)`；现在为
   `O(nodes + matched_nodes * boundary_edges)`。
2. `EdgeAdmission` 在构造时建立 `contour_id -> OrderedContour*` 哈希表。
   每条候选边不再线性扫描轮廓集合。
3. `ContourPolygonExtractor` 在标签化时记录每个 component 的格子；
   `BuildBoundary` 只遍历该 component 的格子，避免
   `O(components * map_cells)`。
4. `GraphUpdater` 的节点合并和新建边候选使用局部位置桶；查询半径内的
   节点才参与距离比较，保持原有 NodeId tie-break。
5. 删除 `ContourDetector` 中未使用的 `PointPolygonDistance`。
6. `FarMapEvidence` 的重复构造收敛为 `MakeMapEvidence`，route/graph planner
   共享同一份证据语义。
7. 回放探针新增 `update_ms`，把图更新和查询延迟分开记录。
8. `VisibilityNode` 增加 `active / covered / finalized / observation_count`，
   `FARGRAPH 3` 保留这些状态；`node_state_flags` 和 navpoint 回归验证状态推进。
9. `GraphMsger` 重复边改为证据合并：valid、confirmations、clearance、
   terrain/trajectory/contour 标志不再直接丢弃。
10. `ContourGraph::Covers` 移植 `IsInCoverageDirPairs`，用机器人/navpoint
    锚点和表面楔形计算 `covered`，并在有效边内做两跳、2 m 的局部覆盖传播。
11. `PlannerVisualizer` 新增 `far_nodes_active` / `far_nodes_covered` Marker，
    让 Autoviz 能直接看到局部激活和覆盖状态。
12. 新增 `long_run_stability`：40 次增量 revision 仍守住节点预算并保持路线。
13. 新增 `RefreshNodeStates`：每轮按机器人位置更新 `near_node/wide_near`，
    `active` 按 FAR `IsActivateNavNode` 保持粘性；新增 `near_wide_activation` 回归。
14. `ReconnectNearbyNodes` 对观测/受影响节点补做邻域重连，复用同一套
    `IsSimilarConnectInDiection`；全量首建由 `CreateEdges` 覆盖，避免重复校验。
15. `GraphPlanner` 改为带欧氏启发式的 A*；重建路径时按 FAR 省略凹点，且仅在
    替换弦通过多边形与安全校验时生效。
16. 新增 `ReevaluateCorners`：每次观测都重建轮廓链并检查节点是否仍在链上；
    缺失节点累计 `clear_dumper_count`，超过 `clear_dumper_thred` 才删除。
    重复地图版本也执行这一步，修复了源端停止发布新格子后节点永不老化的缺口。
17. 新增 `FarPlannerMetrics`：在所有权锁内记录成功更新次数、查询次数、最近/累计
    更新与查询耗时，以及节点、边和 covered 规模；`native_metrics` 回归覆盖读取。
18. 新增 `multi_robot_graph_merge`：两台机器人分别观测不同区域后，按位置合并
    `FARGRAPH`，新顶点只增加一次，重复交换保持身份不重复。
19. `PlannerVisualizer` 新增 `far_planner_convex_hulls` 与
    `far_planner_convex_hull_fill`；`PolygonGeometry::ConvexHull` 只对实心障碍轮廓
    生成凸包，房间边界 ring 保持轮廓线。
20. 新增 `render_far_incremental.py`：按扫描帧重建图，输出四联增量图、GIF 和
    逐帧凸包叠加；`convex_hull` 回归覆盖凸包去内部点和共线点。

## 4. 实测

AutoSim `random_room`，seed 510，141 帧，118,034 点，180x180 栅格，0.1 m：

| 指标 | 结果 |
| --- | ---: |
| 默认模式图 | 381 顶点 / 113 轮廓 / 7,058 保留边 / 736 valid |
| 默认路线 | 11.7547 m，3 个路径点，4 ms |
| 默认图更新 | 10 次全量构建：min 130 / median 139.5 / mean 142.5 / max 159 ms |
| 峰值内存 / CPU | RSS 125,928 KB；单次构建 user 0.209 s + sys 0.015 s |
| 生产代码规模 | 10,964 行（不含 2,511 行测试）；上游核心/插件约 11,913 行 |
| 拓扑 parity 图 | 395 顶点 / 5,020 边 / 706 valid / 115 轮廓边 |
| 拓扑近目标 | 1.13137 m，成功 |
| 拓扑 5.6 m / 12.1 m | 无路 |
| 测试 | 54/54：35 graph + 8 planner + 2 server + 9 route service |

复现命令：

```bash
cd /workspace/autonomy/build/autonomy
./bin/autonomy_far_incremental_graph_test
./bin/autonomy_native_far_planner_test
./bin/autonomy_far_server_test
./bin/autonomy_native_route_service_test
./bin/autonomy_native_far_planner_test \
  --far-map /workspace/autonomy/artifacts/far_planner_paper/far_planner_lidar.map \
  --start -1.8 -0.8 --goal -8.55 6.45
```

## 5. 平台适配与等价实现

这些差异来自“无 ROS、无 PCL、单机原生部署”的工程约束，不是功能缺失：

1. FAR 的 `is_active / is_covered / is_finalized` 字段、观测计数、覆盖楔形、
   局部覆盖传播、近远集、粘性激活、局部邻域重连和 `FARGRAPH 3` 已落地；
   `require_covered_nodes` 默认开启，A* 只搜索 covered 邻接。失败时 attempted
   诊断路径使用全图 BFS 回退，不会把未覆盖弦提升为成功路线。
   `ReEvaluateCorner` 的逐节点清除投票已移植；FAR 的 RANSAC 表面方向池仍未
   逐函数复刻，原生侧用精确多边形凸凹分类替代。
   诊断：当前最终图 381 节点中 covered=310；covered 子图从起点可达 236 个
   节点且目标可达；全图可达 291 个。
2. 多机器人图的导出、按位置合并和重复交换已实现并有回归；Autolink 传输属于任务层，
   原生规划器不绑定 ROS `graph_msger` 的消息周期。
3. FAR 的 `MapHandler` 动态障碍衰减、free/obs 全量网格和 `IsPointNearNewPoints`
   被原生 Costmap/ScanHandler 的局部 overlay 替代。
4. FAR 的 RViz 插件和 `boundary_handler` 交互控制台由 Autoviz marker 和
   `BoundaryHandler` 原生轮廓替代。
5. `edge_deletion_votes` 已接入连续阻塞计数；边失效后仍保留记录，便于障碍
   消失后的恢复窗口。
6. `ScanHandler` 按 FAR `SetScanCloud` 后立即 `SetRayCloud` 的顺序处理每个
   点，修复 `DynamicObstacles()` 恒为空的问题；新增 `scan_dynamic_obstacle`
   回归。

因此当前结论是：单机核心规划链路、参考视频效果、动态障碍、图交换和多机图合并
均已对齐；剩余差异是 ROS/PCL/RViz 组件的原生替换，不改变规划结果契约。

## 6. 视频参考对照

对照视频：

- `https://www.bilibili.com/video/BV1ig411T7hJ/`：tunnel 场景，黑色点云上的全局
  可见图，青绿色边、蓝紫路径、黄色 dead-end、红色目标。
- `https://www.bilibili.com/video/BV1wg411M78B/`：FAR 在已知/未知环境中的
  全局规划，画面同时给出 RGB/深度/语义信息。

本项目的 `far_planner_video_style.png` 使用 AutoSim 真实 LiDAR 点云和当前
FAR 图/路径叠加同样的视觉元素：灰色点云、青绿色 valid graph、蓝紫路线、
绿色起点、红色目标、黄色 dead-end、`Speed x16`。`far_planner_3d_trajectory.png`
对应 method 风格，`far_planner_paper_method_and_graph.png` 对应 3D+2D 双面板。
这些是效果级对照，不是视频逐帧复刻。
