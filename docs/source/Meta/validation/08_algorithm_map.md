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
| 五节齐全 | 54 |
| 至少一张图 | 54 |
| 缺数学原理 | 1 |

只统计算法与机制页：overview、quickstart、architecture、guide 四类上手页不要求五节，因此不计入分母。五节齐全只说明「有这几节」，不说明写得好；它是一条下限。

## 逐页矩阵

每章一张表，列与上表一致。页名相对章目录，子目录用斜杠标注。

### 定位

本章纳入 3 页：五节齐全 3 页，至少一张图 3 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../../03_autonomy/localization/03_math.md) | 是·6 | 是 | 是 | 是 | 是 |
| [06_argus](../../03_autonomy/localization/06_argus.md) | 是·5 | 是 | 是 | 是 | 是 |
| [09_odometry_fusion](../../03_autonomy/localization/09_odometry_fusion.md) | 是·6 | 是 | 是 | 是 | 是 |

### 地图

本章纳入 4 页：五节齐全 4 页，至少一张图 4 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_map_components](../../03_autonomy/map/02_map_components.md) | 是·1 | 是 | 是 | 是 | 是 |
| [03_costmap2d](../../03_autonomy/map/03_costmap2d.md) | 是·1 | 是 | 是 | 是 | 是 |
| [04_grid_map](../../03_autonomy/map/04_grid_map.md) | 是·4 | 是 | 是 | 是 | 是 |
| [05_esdf](../../03_autonomy/map/05_esdf.md) | 是·5 | 是 | 是 | 是 | 是 |

### 规划

本章纳入 7 页：五节齐全 7 页，至少一张图 7 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_planner_algorithms](../../03_autonomy/planning/02_planner_algorithms.md) | 是·3 | 是 | 是 | 是 | 是 |
| [03_navfn](../../03_autonomy/planning/03_navfn.md) | 是·3 | 是 | 是 | 是 | 是 |
| [04_dijkstra](../../03_autonomy/planning/04_dijkstra.md) | 是·1 | 是 | 是 | 是 | 是 |
| [05_theta_star](../../03_autonomy/planning/05_theta_star.md) | 是·2 | 是 | 是 | 是 | 是 |
| [06_far_planner](../../03_autonomy/planning/06_far_planner.md) | 是·1 | 是 | 是 | 是 | 是 |
| [07_tare_exploration](../../03_autonomy/planning/07_tare_exploration.md) | 是·5 | 是 | 是 | 是 | 是 |
| [08_coverage_fields2cover](../../03_autonomy/planning/08_coverage_fields2cover.md) | 是·5 | 是 | 是 | 是 | 是 |

### 控制

本章纳入 19 页：五节齐全 19 页，至少一张图 19 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_checkers](../../03_autonomy/control/02_checkers.md) | 是·3 | 是 | 是 | 是 | 是 |
| [03_velocity_smoother](../../03_autonomy/control/03_velocity_smoother.md) | 是·2 | 是 | 是 | 是 | 是 |
| [04_controller_algorithms](../../03_autonomy/control/04_controller_algorithms.md) | 是·3 | 是 | 是 | 是 | 是 |
| [01_simple_goal_checker](../../03_autonomy/control/checker/01_simple_goal_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [02_position_goal_checker](../../03_autonomy/control/checker/02_position_goal_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [03_stopped_goal_checker](../../03_autonomy/control/checker/03_stopped_goal_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [04_simple_progress_checker](../../03_autonomy/control/checker/04_simple_progress_checker.md) | 是·3 | 是 | 是 | 是 | 是 |
| [05_pose_progress_checker](../../03_autonomy/control/checker/05_pose_progress_checker.md) | 是·1 | 是 | 是 | 是 | 是 |
| [01_graceful_controller](../../03_autonomy/control/controller/01_graceful_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [02_mppi_controller](../../03_autonomy/control/controller/02_mppi_controller.md) | 是·3 | 是 | 是 | 是 | 是 |
| [03_rpp_controller](../../03_autonomy/control/controller/03_rpp_controller.md) | 是·4 | 是 | 是 | 是 | 是 |
| [04_nmpc_controller](../../03_autonomy/control/controller/04_nmpc_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [05_neupan_controller](../../03_autonomy/control/controller/05_neupan_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [06_sando_controller](../../03_autonomy/control/controller/06_sando_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [07_policy_controller](../../03_autonomy/control/controller/07_policy_controller.md) | 是·2 | 是 | 是 | 是 | 是 |
| [08_sand_execution_safety](../../03_autonomy/control/controller/08_sand_execution_safety.md) | 是·3 | 是 | 是 | 是 | 是 |
| [09_native_exploration_io](../../03_autonomy/control/controller/09_native_exploration_io.md) | 是·1 | 是 | 是 | 是 | 是 |
| [10_defm_sand_training](../../03_autonomy/control/controller/10_defm_sand_training.md) | 是·3 | 是 | 是 | 是 | 是 |
| [01_velocity_smoother_impl](../../03_autonomy/control/smoother/01_velocity_smoother_impl.md) | 是·1 | 是 | 是 | 是 | 是 |

### 感知

本章纳入 13 页：五节齐全 13 页，至少一张图 13 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../../03_autonomy/perception/03_math.md) | 是·5 | 是 | 是 | 是 | 是 |
| [06_sensor_pipeline](../../03_autonomy/perception/06_sensor_pipeline.md) | 是·3 | 是 | 是 | 是 | 是 |
| [07_vision_detection](../../03_autonomy/perception/07_vision_detection.md) | 是·3 | 是 | 是 | 是 | 是 |
| [08_obstacle_perception](../../03_autonomy/perception/08_obstacle_perception.md) | 是·1 | 是 | 是 | 是 | 是 |
| [09_depth_estimation](../../03_autonomy/perception/09_depth_estimation.md) | 是·5 | 是 | 是 | 是 | 是 |
| [10_base](../../03_autonomy/perception/10_base.md) | 是·1 | 是 | 是 | 是 | 是 |
| [11_follow](../../03_autonomy/perception/11_follow.md) | 是·1 | 是 | 是 | 是 | 是 |
| [12_exploration](../../03_autonomy/perception/12_exploration.md) | 是·4 | 是 | 是 | 是 | 是 |
| [13_multisensor_observation](../../03_autonomy/perception/13_multisensor_observation.md) | 是·2 | 是 | 是 | 是 | 是 |
| [14_defm_depth_features](../../03_autonomy/perception/14_defm_depth_features.md) | 是·1 | 是 | 是 | 是 | 是 |
| [15_room_segmentation](../../03_autonomy/perception/15_room_segmentation.md) | 是·5 | 是 | 是 | 是 | 是 |
| [16_lidar_centerpoint](../../03_autonomy/perception/16_lidar_centerpoint.md) | 是·8 | 是 | 是 | 是 | 是 |
| [17_tracking](../../03_autonomy/perception/17_tracking.md) | 是·7 | 是 | 是 | 是 | 是 |

### 预测

本章纳入 2 页：五节齐全 2 页，至少一张图 2 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../../03_autonomy/prediction/03_math.md) | 是·6 | 是 | 是 | 是 | 是 |
| [06_motion_models](../../03_autonomy/prediction/06_motion_models.md) | 是·4 | 是 | 是 | 是 | 是 |

### 仿真

本章纳入 4 页：五节齐全 3 页，至少一张图 3 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [03_math](../../07_autosim/03_math.md) | 是·4 | 是 | 是 | 是 | 是 |
| [06_autosim](../../07_autosim/06_autosim.md) | 是·5 | 是 | 是 | 是 | 是 |
| [08_vehicle_stage](../../07_autosim/08_vehicle_stage.md) | 是·3 | 是 | 是 | 是 | 是 |
| [10_dataset](../../07_autosim/10_dataset.md) | — | — | — | — | — |

### 导航编排

本章纳入 3 页：五节齐全 3 页，至少一张图 3 页。

| 页面 | 数学 | 数据流 | 参数 | 使用 | 失败 |
|---|---|---|---|---|---|
| [02_bt_algorithms](../../03_autonomy/task/navigator/02_bt_algorithms.md) | 是·6 | 是 | 是 | 是 | 是 |
| [03_bt_engine](../../03_autonomy/task/navigator/03_bt_engine.md) | 是·1 | 是 | 是 | 是 | 是 |
| [04_navigate_to_pose](../../03_autonomy/task/navigator/04_navigate_to_pose.md) | 是·1 | 是 | 是 | 是 | 是 |


## 允许的例外

三类页面不计入上表，理由写在下面，随时可以复核：

| 页面 | 为何不计入 |
|---|---|
| [05_bt_plugins](../../03_autonomy/task/navigator/05_bt_plugins.md) | 插件注册表：类名与注册名对照，不含推导 |
| [07_gzsim_mujoco](../../07_autosim/07_gzsim_mujoco.md) | 外部引擎后端说明：Gazebo Sim 与 MuJoCo 的加载、传感与限制 |

角色页（`overview`、`quickstart`、`architecture`、`guide`、`usage`）按章节骨架只负责导航与上手，不要求五节齐全。

## 缺口清单

按「缺得最多」排序，补页时从这里挑：

| 页面 | 缺少 |
|---|---|
| [10_dataset](../../07_autosim/10_dataset.md) | 数学、数据流、参数、使用、失败 |