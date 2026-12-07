# 接入、调参与故障定位

## 接入检查

1. 确认 PlannerServer 注册了 FAR 和 tare_planner。先用同一世界坐标系发起点到点查询，确认起终点约束、返回路径、地图版本与碰撞边界。
2. 通过 autonomy.task --native_rgbd_config /path/to/platform.yaml 装配 RGB-D 平台。YAML 的 clock_domain 要求为 system，深度、CameraInfo、静态 TF 和 Atlas 里程计的坐标系与时间域须匹配。
3. 在 YAML 中引用实际 CameraInfo、静态 TF 和 exploration_options_json。核对实际机器人尺寸、地图上下界、导航基座坐标系和保存目录。
4. 在已知小范围提交探索任务。先检查观测能否持续进入、候选是否有可行路段、执行后待处理实测工作是否下降，再分别验证返航和保存。

可参考[加载器测试的 YAML 结构](../../../task/exploration/native_rgbd_platform_loader_test.cpp)和[任务命令行入口](../../../task/task_main.cpp)。测试中的话题、外参与范围用于夹具，部署时填写实际设置。

## 共享 JSON 示例

以下片段用于已有完整平台 YAML 的小范围回放，假设导航坐标系是 map、YAML 的 robot_radius 为 0.25 m。它以一次局部选集尝试作为可复现基线，保留前沿工作。根据机器人和测试场景替换数值。

~~~json
{
  "map_frame": "map",
  "grid_cell_size_m": 4.0,
  "grid_nearby_radius": 1,
  "viewpoint_resolution_m": 0.5,
  "viewpoint_yaw_samples": 8,
  "collision_radius_m": 0.25,
  "use_frontier_points": true,
  "min_frontier_cluster_size": 3,
  "frontier_cluster_tolerance_m": 1.0,
  "local_path_optimization_iters": 1,
  "tsp_exact_max_nodes": 10,
  "tsp_use_two_opt": true,
  "keypose_spacing_m": 1.0,
  "lookahead_distance_m": 1.0,
  "at_home_dist_m": 0.3
}
~~~

## 单变量调参顺序

| 顺序 | 首选检查或调整 | 记录与判断 |
|---|---|---|
| 1. 几何与传感 | 外参、地板、足迹、高度和标定量程。再调整体素边长与观测有效期。 | 记录同一墙面是否稳定、地面是否连通、位姿与几何版本是否一致。 |
| 2. 前沿 | 固定地图分辨率，先调 frontier_cluster_tolerance_m，再调 min_frontier_cluster_size。 | 容差过大容易串联隔开的前沿，点数门槛过高容易丢失门口小簇。记录过滤前后的样本和簇数。 |
| 3. 视点和区域 | 先调 viewpoint_resolution_m，再调 viewpoint_yaw_samples，最后调整区域边长与局部范围。 | 记录每页候选、有效预测、完整扫查耗时和跨区域次数。 |
| 4. 局部增量 | 从固定种子、最少尝试开始。分别调表面和前沿门槛，再增加选集尝试。 | 记录实际增益和路线时间，比较达到同等实测覆盖需要的行驶时间。 |
| 5. 全局排序 | FAR 有向成本稳定后调整 tsp_exact_max_nodes、tsp_use_two_opt。 | 记录路线查询次数、排序耗时、访问顺序与返航可行性。关注阈值升高后的内存。 |
| 6. 执行和完成 | 调前瞻和任务预算。启用三维视线时核对数据版本和体积范围。 | 记录前瞻进度、精确到达失败、观测回执以及完成判定原因。 |

A/B 对照固定输入、地图起始状态、起点、边界、种子和 FAR 配置。用单房间、窄门、动态遮挡、远区迁移和返航分别回放。每次保存配置、轨迹、真实覆盖图、路径失败分类、平均与 P95/P99 规划延迟。

## 常见症状

| 症状 | 先查什么 | 接下来怎么查 |
|---|---|---|
| 一直等待传感器 | EXPLORATION_SENSOR_WAIT、时钟域、观测有效期、Atlas 状态 | 对比采集和融合时间戳，核对世界坐标系与传感能力掩码 |
| 地图存在但前沿为零 | 体积是否兼容、自由和未知状态是否正确、垂直结构是否完整 | 检查候选、过滤和聚类各阶段，再核对阈值与多边形 |
| 有前沿却没有候选 | EXPLORATION_SELECT、EXPLORATION_PENDING、足迹/净空和可达性 | 核对边界与地板数据，按同一版本独立查 FAR |
| 在区域间来回切换 | 位姿稳定性、区域尺度、路线证据 | 固定种子与回放，先比较重试原因和实测进入记录，再调动量 |
| 目标已选但执行失败 | EXPLORATION_PLAN_SELECTED、EXPLORATION_ADAPT、导航回执 | 对比原始位姿、适配位姿和精确终点，定位中间点或终点失败 |
| 到达后覆盖未减少 | 观测时间窗、命中端点、航向、质量和来源掩码 | 对照 CoverageId、观测回执和已处理前缀 |
| 看似覆盖完但任务未结束 | 未解决区域、重访、全域候选扫查、地图和图融合前缀 | 逐源对照有效观测序号、几何版本及完成确认轮次 |

相关日志见[策略选择](../../planner/tare_planner/strategy/hierarchical_coverage_strategy.cpp)、[任务会话](../../../task/exploration/exploration_session.cpp)、[目标适配](../../../task/exploration/integration/goal_pose_adapter.cpp)。

## 回归入口

已有 CMake 测试构建可运行以下目标。核心用例覆盖球面遮挡、候选地板、滚动占用射线、前沿、路径和图搜索。部署验收还应回放真实输入或另行执行闭环场景。

~~~bash
ctest --test-dir /path/to/build --output-on-failure -R '^planning[.]tare_(planner|frontier)_test$'
~~~

[测试构建入口](../../CMakeLists.txt)、[核心测试](../../planner/tare_planner/tare_planner_test.cpp)
