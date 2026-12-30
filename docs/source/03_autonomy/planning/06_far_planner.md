# FAR：动态可见性图规划器

FAR 从障碍轮廓提取顶点，在可见顶点之间连边，路径由这些直线段拼成。图随周围地形增量更新。native 实现位于 `autonomy/planning/planner/far_planner/`，算法核沿用 CMU FAR，输入输出使用 Autolink 与 `automsgs`。

FarPlanner 由 PlannerServer 持有。探索策略通过同一份 `FarRoutePlanner` 查询路线，不创建第二份图。

**什么时候用它。** 障碍轮廓清晰、需要在大范围里反复查询全局路线时使用。二维路线不认证三维执行。

## 算法层次

1. 感知：`/terrain_cloud`、`/scan_cloud`、`/terrain_local_cloud`、`/odom` 进入 `MapHandler` / `ScanHandler`。
2. 轮廓：`ContourDetector` 提取障碍轮廓，`ContourGraph` 匹配导航顶点。
3. 可见图：`DynamicGraph` 增删顶点与边，并做投票确认。
4. 搜索：`GraphPlanner` 接入目标并给出全局节点路径。
5. 编码：`route_encoder` 把节点路径写成 PlannerServer 需要的完整折线。

未收到地形云时，Costmap occupancy 会转成 FAR 强度编码云，作为 native 回退输入。距离、线段相交、点在多边形内和凸包复用 `autonomy/common/math`。

## 数据流与接口

`QueryRoute` 读取 `MapReadView`，接入最新感知，更新可见图，再搜索路径。start / goal、odom 与点云若坐标系不是 `map`，先做 TF 变换。路径、图快照与证据分别使用 `nav_msgs/Path`、`geometry_msgs/Graph` 与 `GetPlan::GraphEvidence`。

| 接口 | 名称 | 说明 |
|---|---|---|
| service | `/get_plan` | 原生路线查询，`automsgs::srvs::GetPlan` |
| action | `/compute_path_to_pose` | `planner_id` 填 `far_planner` 时走同一份图 |
| 输入 | `/terrain_cloud` | 原版 surround terrain |
| 输入 | `/odom` | 原版里程计 |
| 输入 | `/scan_cloud`、`/terrain_local_cloud` | 动态环境下的扫描与局部地形 |
| 输出 | 完整路径与图证据 | `CreatePlan` 返回折线，不是单个航点 |
| 输出 | `/robot_vgraph` | 编码后的可见图 |

`evidence_only` 只刷新地图与图证据，不生成路径。服务不读取另一次请求留下的 `LastRoute()`。

## 参数

算法默认值对齐原版 `default.yaml`：`robot_dim=0.8`、`sensor_range=30`、`goal_adjust_radius=2.0`、`path_momentum_thred=3`、`is_static_env=true`。

| 参数 | 默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `robot_dim` | 0.8 | FAR 机器人尺寸 | 过小易擦碰障碍边缘，过大导致窄通道不可通行 |
| `goal_adjust_radius` | 2.0 | 目标重投影半径 | 过小在障碍边缘易规划失败，过大偏离原始目标点 |
| `momentum_threshold` | 3 | 路径动量复用次数 | 过小路径易抖动，过大对动态障碍响应变慢 |
| `sensor_range` | 30 | 传感器范围 | 过小过早截断远距可见边，过大引入远端噪声点 |
| `is_static_env` | true | 静态环境时跳过扫描与局部地形 | 动态场景下保持 true 会忽略移动障碍更新 |
| `terrain_cloud_channel` | `/terrain_cloud` | surround terrain 话题 | 话题名不匹配时只能回退到 Costmap 占据栅格 |
| `odom_channel` | `/odom` | 里程计话题 | 缺失里程计时无法维护机器人当前位置与图更新 |
| `allow_unknown` | 部署 true | occupancy 回退时是否把未知格当作可通行 | 设为 false 在未探索区域可能无法生成初始全局路径 |

`maximum_nodes`、`edge_confirmation_votes`、`terrain_corridor_radius` 等历史字段仍留在 proto 中，当前不驱动调度器。

更细的目录、数据流和接口见 [`autonomy/planning/docs/far_planner/`](../../../../autonomy/planning/docs/far_planner/README.md)。

## 使用指南

```bash
cat > /tmp/far.json <<'EOF'
{"start": {"pose": {"position": {"x": 0.0, "y": 0.0}}},
 "goal": {"pose": {"position": {"x": 12.0, "y": 4.0}}},
 "planner_id": "far_planner"}
EOF
autolink service call /get_plan \
  "$(cat /tmp/far.json)" \
  --type automsgs.srvs.GetPlan.Request --timeout 5
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 图一直不初始化 | 没有 odom / start，或 surround 障碍云为空 | 检查 `/odom`、请求起点和地形输入 |
| 轮廓明显错位 | 点云或 odom 不在 `map`，且 TF 失败 | 检查坐标系与 TF |
| 动态障碍不更新 | `is_static_env=true` | 改为 `false`，并提供 scan 与 local terrain |
| 目标附近无路 | 目标落在障碍内且超出 `goal_adjust_radius` | 调整目标或增大重投影半径 |
