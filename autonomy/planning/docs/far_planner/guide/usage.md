# 使用

[概述](../README.md) · [命名](naming.md) · [架构](architecture.md) · [算法](algorithm.md) · [数据流](dataflow.md) · [接口](../api/interfaces.md) · [对齐](../alignment.md)

## 配置入口

| 入口 | 位置 |
| --- | --- |
| proto | [`far_planner.proto`](../../../proto/far_planner.proto) |
| 插件设置 | `PlannerSettings`（`options.hpp`） |
| 会话设置 | `RoutePlannerOptions`（`options.hpp`） |
| 算法默认值 | `SchedulerOptions`，对应原版 `default.yaml` |

插件注册名：`far_planner`。`planner_plugins` 写入该 id 后，PlannerServer 加载 `FarPlanner`。

## 部署检查

1. Costmap 或 `MapViewSource` 能提供带 `map_epoch` 与 `geometry_revision` 的 `MapReadView`。
2. 默认订阅 `/terrain_cloud`。未收到地形云时使用 occupancy 回退。话题名不同时修改 `terrain_cloud_channel`。
3. 动态环境将 `is_static_env` 设为 `false`，并保证 `/scan_cloud` 与 `/terrain_local_cloud` 有数据。
4. 默认订阅 `/odom`；无 odom 样本时使用规划请求中的 start。
5. 需要局部边界时设置 `is_pub_boundary=true`，并保留非空 `boundary_channel`。

字段默认值与接线范围见 [接口](../api/interfaces.md)。通道默认名见 [命名与目录](naming.md)。

## 查询示例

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

`/compute_path_to_pose` 在 `planner_id` 为 `far_planner` 时走同一份图。

## 构建

CMake 对 `autonomy/planning` 使用递归源文件收集。Bazel 目标 `//autonomy/planning:autonomy_planning` 通过 `planner/far_planner/**/*.cpp` 收集实现。

```bash
cmake --build . --target autonomy_planning
```

## 失败模式

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 图一直不初始化 | 没有 odom / start，或 surround 障碍云为空 | 检查 `/odom`、请求起点和地形输入 |
| 轮廓明显错位 | 点云或 odom 不在 `map`，且 TF 失败 | 检查坐标系与 TF |
| 动态障碍不更新 | `is_static_env=true` | 改为 `false`，并提供 scan 与 local terrain |
| 目标附近无路 | 目标落在障碍内且超出 `goal_adjust_radius` | 调整目标或增大重投影半径 |
| `/get_plan` 返回 `UNAVAILABLE` | 插件未加载或地图尚未就绪 | 检查 `planner_plugins` 与 Costmap / `MapViewSource` |
