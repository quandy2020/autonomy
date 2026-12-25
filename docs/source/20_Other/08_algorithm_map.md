# 算法覆盖矩阵

纳入统计的算法与机制页，逐页核对五节（数学原理、数据流、参数、使用、失败边界）与配图。
「是」由标题与图片语法直接判定，不靠人工登记；本页由 `docs/tools/gen_algorithm_map.py` 生成，
`--check` 会在过期时报错。

## 怎么读

| 列 | 判定规则 | 读到「—」时去哪里补 |
|---|---|---|
| 数学 | 存在 `数学原理` 小节，或正文含独立公式；`是·N` 的 N 是独立公式块数 | 推导型算法页必须补；纯接口页可豁免 |
| 数据流 | 存在 `数据流与接口` 或 `数据流` | 先写输入、输出与调用方 |
| 参数 | 存在含「参数」的二级或三级小节 | 配四列表：参数 / 类型与默认值 / 作用 / 调错的后果 |
| 使用 | 存在 `使用指南` | 给一条能跑的命令或一次可验证的调用 |
| 失败 | 存在 `失败模式` 或 `失效条件` | 写现象、原因与处理 |
| 图 | 至少一处 Markdown 图片引用 | 图注写清看什么 |

## 总览

| 项 | 数量 |
|---|---|
| 纳入统计的算法与机制页 | 55 |
| 五节齐全 | 55 |
| 至少一张图 | 55 |
| 缺数学原理 | 0 |

只统计算法与机制页：overview、quickstart、architecture、guide 四类上手页不要求五节，因此不计入分母。五节齐全只说明「有这几节」，不说明写得好；它是一条下限。

## 逐页矩阵

每章一张表，列与上表一致。页名相对章目录，子目录用斜杠标注。

### 定位

本章纳入 3 页：五节齐全 3 页，至少一张图 3 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../06_Localization/03_math.md) | 是·6 | 是 | 是 | 是 | 是 |
| [06_argus](../06_Localization/06_argus.md) | 是·5 | 是 | 是 | 是 | 是 |
| [09_odometry_fusion](../06_Localization/09_odometry_fusion.md) | 是·6 | 是 | 是 | 是 | 是 |

### 地图

本章纳入 4 页：五节齐全 4 页，至少一张图 4 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_map_components](../07_Map/02_map_components.md) | 是·1 | 是 | 是 | 是 | 是 |
| [03_costmap2d](../07_Map/03_costmap2d.md) | 是·1 | 是 | 是 | 是 | 是 |
| [04_grid_map](../07_Map/04_grid_map.md) | 是·4 | 是 | 是 | 是 | 是 |
| [05_esdf](../07_Map/05_esdf.md) | 是·5 | 是 | 是 | 是 | 是 |

### 规划

本章纳入 7 页：五节齐全 7 页，至少一张图 7 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_planner_algorithms](../08_Planning/02_planner_algorithms.md) | 是·3 | 是 | 是 | 是 | 是 |
| [03_navfn](../08_Planning/03_navfn.md) | 是·3 | 是 | 是 | 是 | 是 |
| [04_dijkstra](../08_Planning/04_dijkstra.md) | 是·1 | 是 | 是 | 是 | 是 |
| [05_theta_star](../08_Planning/05_theta_star.md) | 是·2 | 是 | 是 | 是 | 是 |
| [06_far_planner](../08_Planning/06_far_planner.md) | 是·1 | 是 | 是 | 是 | 是 |
| [07_tare_exploration](../08_Planning/07_tare_exploration.md) | 是·5 | 是 | 是 | 是 | 是 |
| [08_coverage_fields2cover](../08_Planning/08_coverage_fields2cover.md) | 是·5 | 是 | 是 | 是 | 是 |

### 控制

本章纳入 20 页：五节齐全 20 页，至少一张图 20 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_checkers](../09_Control/02_checkers.md) | 是·3 | 是 | 是 | 是 | 是 |
| [03_velocity_smoother](../09_Control/03_velocity_smoother.md) | 是·2 | 是 | 是 | 是 | 是 |
| [04_controller_algorithms](../09_Control/04_controller_algorithms.md) | 是·3 | 是 | 是 | 是 | 是 |
| [05_manipulation](../09_Control/05_manipulation.md) | 是·2 | 是 | 是 | 是 | 是 |
| [checker/01_simple_goal_checker](../09_Control/checker/01_simple_goal_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [checker/02_position_goal_checker](../09_Control/checker/02_position_goal_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [checker/03_stopped_goal_checker](../09_Control/checker/03_stopped_goal_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [checker/04_simple_progress_checker](../09_Control/checker/04_simple_progress_checker.md) | 是·3 | 是 | 是 | 是 | 是 |
| [checker/05_pose_progress_checker](../09_Control/checker/05_pose_progress_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [controller/01_graceful_controller](../09_Control/controller/01_graceful_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [controller/02_mppi_controller](../09_Control/controller/02_mppi_controller.md) | 是·3 | 是 | 是 | 是 | 是 |
| [controller/03_rpp_controller](../09_Control/controller/03_rpp_controller.md) | 是·4 | 是 | 是 | 是 | 是 |
| [controller/04_nmpc_controller](../09_Control/controller/04_nmpc_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [controller/05_neupan_controller](../09_Control/controller/05_neupan_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [controller/06_sando_controller](../09_Control/controller/06_sando_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [controller/07_policy_controller](../09_Control/controller/07_policy_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [controller/08_sand_execution_safety](../09_Control/controller/08_sand_execution_safety.md) | 是·3 | 是 | 是 | 是 | 是 |
| [controller/09_native_exploration_io](../09_Control/controller/09_native_exploration_io.md) | 是·1 | 是 | 是 | 是 | 是 |
| [controller/10_defm_sand_training](../09_Control/controller/10_defm_sand_training.md) | 是·3 | 是 | 是 | 是 | 是 |
| [smoother/01_velocity_smoother_impl](../09_Control/smoother/01_velocity_smoother_impl.md) | 是·1 | 是 | 是 | 是 | 是 |

### 感知

本章纳入 13 页：五节齐全 13 页，至少一张图 13 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../10_Perception/03_math.md) | 是·5 | 是 | 是 | 是 | 是 |
| [06_sensor_pipeline](../10_Perception/06_sensor_pipeline.md) | 是·3 | 是 | 是 | 是 | 是 |
| [07_vision_detection](../10_Perception/07_vision_detection.md) | 是·3 | 是 | 是 | 是 | 是 |
| [08_obstacle_perception](../10_Perception/08_obstacle_perception.md) | 是·1 | 是 | 是 | 是 | 是 |
| [09_depth_estimation](../10_Perception/09_depth_estimation.md) | 是·5 | 是 | 是 | 是 | 是 |
| [10_base](../10_Perception/10_base.md) | 是·1 | 是 | 是 | 是 | 是 |
| [11_follow](../10_Perception/11_follow.md) | 是·1 | 是 | 是 | 是 | 是 |
| [12_exploration](../10_Perception/12_exploration.md) | 是·4 | 是 | 是 | 是 | 是 |
| [13_multisensor_observation](../10_Perception/13_multisensor_observation.md) | 是·2 | 是 | 是 | 是 | 是 |
| [14_defm_depth_features](../10_Perception/14_defm_depth_features.md) | 是·1 | 是 | 是 | 是 | 是 |
| [15_room_segmentation](../10_Perception/15_room_segmentation.md) | 是·5 | 是 | 是 | 是 | 是 |
| [16_lidar_centerpoint](../10_Perception/16_lidar_centerpoint.md) | 是·8 | 是 | 是 | 是 | 是 |
| [17_tracking](../10_Perception/17_tracking.md) | 是·7 | 是 | 是 | 是 | 是 |

### 预测

本章纳入 2 页：五节齐全 2 页，至少一张图 2 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../11_Prediction/03_math.md) | 是·6 | 是 | 是 | 是 | 是 |
| [06_motion_models](../11_Prediction/06_motion_models.md) | 是·4 | 是 | 是 | 是 | 是 |

### 仿真

本章纳入 3 页：五节齐全 3 页，至少一张图 3 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../12_Simulation/03_math.md) | 是·4 | 是 | 是 | 是 | 是 |
| [06_autosim](../12_Simulation/06_autosim.md) | 是·5 | 是 | 是 | 是 | 是 |
| [08_vehicle_stage](../12_Simulation/08_vehicle_stage.md) | 是·3 | 是 | 是 | 是 | 是 |

### 导航编排

本章纳入 3 页：五节齐全 3 页，至少一张图 3 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_bt_algorithms](../16_Navigator/02_bt_algorithms.md) | 是·6 | 是 | 是 | 是 | 是 |
| [03_bt_engine](../16_Navigator/03_bt_engine.md) | 是·1 | 是 | 是 | 是 | 是 |
| [04_navigate_to_pose](../16_Navigator/04_navigate_to_pose.md) | 是·1 | 是 | 是 | 是 | 是 |


## 允许的例外

三类页面不计入上表，理由写在下面，随时可以复核：

| 页面 | 为何不计入 |
|---|---|
| [05_bt_plugins](../16_Navigator/05_bt_plugins.md) | 插件注册表：类名与注册名对照，不含推导 |
| [07_gzsim_mujoco](../12_Simulation/07_gzsim_mujoco.md) | 外部引擎后端说明：Gazebo Sim 与 MuJoCo 的加载、传感与限制 |

角色页（`overview`、`quickstart`、`architecture`、`guide`、`usage`）按章节骨架只负责导航与上手，不要求五节齐全。

## 缺口清单

当前没有缺口：纳入统计的每一页都具备五节。新增算法页后这里会自动出现条目。


## 小结

矩阵把「结构完整」变成可重算的事实：纳入 55 页，五节齐全 55 页，全部配图。
新增算法页时，缺口会自动出现在清单里；补的顺序是先数学与数据流，再参数与使用。

## 延伸阅读

- 写作规范与小节词表：[文档写作规范](../STYLE.md)
- 规模数字如何复核：[数字复核](07_fact_audit.md)
- 七段门禁与两套渲染：[贡献流程](02_contributing.md)

接下来读：[定义了却没人读的配置](09_inert_settings.md)。
