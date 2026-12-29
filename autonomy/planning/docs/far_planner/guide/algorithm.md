# 算法流程

[概述](../README.md) · [命名](naming.md) · [架构](architecture.md) · [数据流](dataflow.md) · [接口](../api/interfaces.md) · [使用](usage.md) · [对齐](../alignment.md)

FAR 把周围障碍建成多边形，在可见顶点之间连边，路径由这些直线段拼成。局部观测增量并入全局可见图；未知环境中规划器先尝试可达路径，再随新观测重规划。一次规划请求的接入与提交见 [数据流](dataflow.md)。

## 总览

```mermaid
flowchart TB
  IN[地形云 / 扫描 / odom]
  MAP[MapHandler / ScanHandler]
  CD[ContourDetector]
  CG[ContourGraph]
  DG[DynamicGraph]
  GP[GraphPlanner]
  ENC[RouteEncoder]

  IN --> MAP
  MAP --> CD
  CD --> CG
  CG --> DG
  DG --> GP
  GP --> ENC
```

| 阶段 | 模块 | 输入 | 输出 |
| --- | --- | --- | --- |
| 地形建模 | `MapHandler`、`ScanHandler` | 强度编码点云、扫描 | 周围障碍云、自由云、地形高度 |
| 轮廓提取 | `ContourDetector` | 周围障碍云、odom 顶点 | 世界坐标系封闭轮廓 |
| 轮廓匹配 | `ContourGraph` | 轮廓、导航图近邻 | 多边形、匹配顶点、未匹配凸角 |
| 可见图更新 | `DynamicGraph` | 未匹配凸角、近邻集 | 全局导航图 |
| 路径搜索 | `GraphPlanner` | 导航图、目标 | 节点路径、下一航点 |
| 路径编码 | `RouteEncoder` | 节点路径、start / goal | `FarRoute` 折线 |

图更新由 `Scheduler::UpdateGraph` 执行，对应原版 `MainLoopCallBack`。路径搜索由 `Scheduler::Plan` 执行，对应原版 `PlanningCallBack`。规划请求会调用这两步；地图就绪后，观测回调也会刷新可见图。

## 1. 地形建模

周围地形云按 FAR 强度编码区分自由空间与障碍。点云先体素滤波并变换到 `world_frame`，再按 `terrain_range` 裁剪。

1. `CloudOperations` 把裁剪云拆成障碍云与自由云。
2. `MapHandler` 把两类点写入滑动网格，并刷新周围障碍云、周围自由云和地形高度。
3. 新出现的障碍点写入 `stacked_new_cloud`，供后续顶点提取与 frontier 判定。

`is_static_env=false` 时额外处理动态障碍：

1. `ScanHandler` 用当前扫描与周围自由云提取动态障碍。
2. 动态点数超过阈值后，从地图网格和周围障碍云中剔除这些点。
3. 动态障碍按时间衰减堆叠，并并入本周期新点。

`is_stop_update=true` 时，地图仍刷新周围云，但不写入新障碍、不提取动态障碍。未收到 `/terrain_cloud` 时，`TerrainIngress` 把 occupancy 转成同等强度编码云。

## 2. 轮廓提取

`ContourDetector::BuildTerrainImageAndExtractContour` 对应原版多边形提取：

1. 以机器人位置为中心，把周围障碍点投影到占用图，并做 3×3 膨胀。
2. 占用图放大后做盒滤波，得到模糊图。
3. 在模糊图上提取封闭轮廓，按拓扑关系去掉内部轮廓。
4. 近似顶点、去掉过近点，并合并近似共线的墙面顶点。
5. 把图像轮廓变换回世界坐标系。

轮廓提取只使用当前局部观测。全局图不在这一步改写。

## 3. 轮廓匹配

`ContourGraph::UpdateContourGraph` 用本帧轮廓重建局部多边形：

1. 周长小于 `robot_diameter * 4` 的轮廓记为柱体，用质心生成一个轮廓顶点。
2. 其余轮廓按顶点生成轮廓节点，并连接前后邻接。
3. 若机器人落入多边形，把自由 odom 样本推到多边形外。
4. 根据相邻边方向计算表面方向，并判定凸、凹或柱体。

随后 `MapHandler` 调整轮廓顶点与导航顶点高度。`DynamicGraph::UpdateGlobalNearNodes` 按距离把导航顶点分成近邻、宽近邻、扩展匹配和边缘集。

`ContourGraph::MatchContourWithNavigationGraph` 把轮廓顶点匹配到近邻导航顶点：

1. 最近且连线不穿过多边形的导航顶点成为匹配对象。
2. 未匹配且方向有效的凸角或柱体进入 `new_convex_vertices`。
3. 匹配后检查多边形是否仍被轮廓边封闭。

## 4. 可见图更新

`DynamicGraph` 把局部轮廓并入全局可见图。

**顶点提取。** `is_stop_update=false` 时，`ExtractGraphNodes` 从 `new_convex_vertices` 生成导航顶点。候选顶点须靠近新观测点或被标记为轮廓必要点，并落在地形邻域与地形表面上。机器人移动足够远时，还会插入 internavigation 航点。

**图更新。** `UpdateNavigationGraph` 按下列顺序执行：

1. 对扩展匹配范围内的顶点重估角点有效性；连续失败达到阈值后进入清除集。
2. 动态环境下，用 `TerrainPlanner` 重估 internavigation 航点之间的轨迹边。
3. 删除已合并顶点，并把重新匹配的边缘顶点补回近邻集。
4. 更新 odom 顶点与宽近邻、新顶点之间的可见边。
5. 图未冻结时：插入新顶点，重连近邻之间的轮廓边与可见边，并刷新 covered / frontier 标记。

可见边同时满足凸连接、表面方向约束、多边形自由连线和地形连通。边的保留由投票队列确认。同一方向上已有更短边时，较长边被抑制。轮廓边只保留每个顶点投票最高的两条。

`UpdateGraph` 结束时：

1. `ContourGraph::ExtractGlobalContours` 刷新全局轮廓、未匹配轮廓和局部边界。
2. `GraphPlanner` 与 `GraphMessenger` 接收当前导航图。
3. `is_pub_boundary=true` 时，局部边界按 `local_planner_range` 过滤后供发布。

导航图非空后，图进入已初始化状态。此后才接受目标。

## 5. 路径搜索

`Plan` 在图已初始化且目标已写入后执行。

1. 用目标周围障碍云与自由云更新目标自由空间栅格。
2. `ReevaluateGoalPosition`：目标若被多边形挡住，在 `goal_adjust_radius` 内做四连通搜索，把目标移到最近自由格；局部目标仍在多边形内时，由 `ContourGraph` 再投影。
3. `UpdateGoalConnections` 对可达顶点投票，把目标接入可见图。
4. `UpdateGraphTraversability` 从 odom 顶点做两次 Dijkstra：
   - 第一次沿全部可见边扩展，写入 attemptable 父节点。
   - 第二次只沿 covered 顶点扩展，写入 free-nav 父节点。
5. `PlanPathToGoal` 重建路径。

到达判定：机器人到调整后目标或原始目标的距离小于收敛距离时，`reach_goal` 为真，并清除当前目标。

路径选择：

| 模式 | 条件 | 搜索范围 |
| --- | --- | --- |
| attemptable | `SetAttemptable(true)`，或 free-nav 不可达且允许自动切换 | 全部可达顶点 |
| free-nav | `SetAttemptable(false)`，且目标沿 covered 顶点可达 | 仅 covered 顶点 |

`command_is_free_nav_` 初始为 `false`。路径重建时跳过凹顶点。下一航点取路径上第一个超出收敛距离的顶点。

动量路径在下列情况复用上一条路径：动量计数未达 `momentum_threshold`，机器人仍远离下一航点，且新航点航向相对上一次规划反向。free-nav 搜索失败且允许自动切换时，改走 attemptable，并标记 `attempted`。

`Plan` 成功后，若下一航点不是目标，调度器按自由方向与航向动量投影该航点。`RouteEncoder` 仍使用节点路径折线，不把投影航点写入 `CreatePlan` 输出。

## 6. 路径编码

`RouteEncoder::Encode` 把节点路径写成 `FarRoute`：

1. 路径以 start 为第一点，随后追加各导航顶点。
2. 距离小于 `1e-4` 的重复点丢弃。
3. 终点改为调整后目标；与请求 goal 的距离大于 `1e-3` 时标记 `goal_adjusted`。
4. 折线长度按相邻点距离累加；中间点航向取前进方向，末点航向取请求 goal 的 yaw。
5. 点数不少于 2 时 `success` 为真。`attempted` 在非 free-nav 路径上为真。`reach_goal` 记录到达判定。`execution_verified` 保持 `false`。

## 周期关系

| 调用 | 前置条件 | 结果 |
| --- | --- | --- |
| `IngestOdom` / 点云接入 | 已 `Initialize` | 写入位姿与地图云 |
| `UpdateGraph` | 已有地形云与 odom | 更新轮廓与可见图 |
| `SetGoal` | 图已初始化 | 写入目标顶点 |
| `Plan` | 图已初始化且目标有效 | 节点路径或失败 |

`ResetEnvironmentAndGraph` 清空地图云、轮廓、可见图和规划状态。`ImportGraph` 把外部编码图合并进当前可见图。一次请求如何触发这些调用，见 [数据流](dataflow.md)。
