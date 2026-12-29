# 参数速查

按参数名找定义页：文档参数表里出现过的键共 658 个，第二列是页面写明的默认值，
第三列是定义它的页。键名大小写敏感，嵌套键用点号分隔。

## 怎么用这一页

- 只记得键名：在本页搜索键名，第三列就是该看的页。
- 一个键出现在多页：先看第一页的默认值，其余页多是用到它的地方。
- 默认值写出两个：说明不同模块同名不同值，按第三列的两页分别看。
- 要改配置：改第三列的页里那段配置块，不要照本页手写一遍。

## 构建（01_Build）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `artifact_dir` | YAML 路径，`~/.autonomy/artifacts` | [编译与部署](../01_Build/02_build_deploy.md) |
| `cross_profile` | YAML 字符串，`rockchip-rk3588-ubuntu2204` | [编译与部署](../01_Build/02_build_deploy.md) |
| `install_prefix` | YAML 路径，`/opt/autonomy` | [编译与部署](../01_Build/02_build_deploy.md) |
| `sysroot.host` | YAML 字符串，未设置 | [编译与部署](../01_Build/02_build_deploy.md) |
| `sysroot.refresh` | YAML bool，false | [编译与部署](../01_Build/02_build_deploy.md) |
| `sysroot.user` | YAML 字符串，未设置 | [编译与部署](../01_Build/02_build_deploy.md) |

## 运行（02_Run）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `dag_conf` | launch 属性，路径 | [多进程栈与容器运行时](../02_Run/03_process_docker.md) |
| `exception_handler` | launch 属性，`respawn` 或 `exit` | [多进程栈与容器运行时](../02_Run/03_process_docker.md) |
| `process_name` | launch 属性，字符串 | [多进程栈与容器运行时](../02_Run/03_process_docker.md) |
| `respawn_limit` | launch 属性，整数，系统栈为 3 | [多进程栈与容器运行时](../02_Run/03_process_docker.md) |

## 算法域（03_autonomy）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `acc_align` | float，6.0 / 6.0 / 6.0 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `acceleration_noise` | double，0.5 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `ackermann_constraints.min_turning_r` | double，0.2 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `actuator_watchdog` | double，0.5 s / 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `allow_backward` | bool，false | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `allow_preemption` | optional bool，未设置即 true | [任务类型](../03_autonomy/task/03_task_types.md) |
| `allow_unknown` | bool，false / NavFn、Dijkstra、Theta* / bool，代码 false / 部署 true | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) · [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [NavFn 规划器](../03_autonomy/planning/03_navfn.md) |
| `along_track` | double，多点树 XML 0.6 / 0.35 | [单点导航树](../03_autonomy/task/navigator/04_navigate_to_pose.md) |
| `alpha_filter_dyaw` | double，0.8 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `alternate_tree_file` | string | [行为树引擎](../03_autonomy/task/navigator/03_bt_engine.md) |
| `always_send_full_costmap` | bool，true | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `angular_acceleration_noise` | double，0.5 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `approach_velocity_scaling_dist` | double，0.6 / double，0.8 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) · [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `asr_decoder` | string，空 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_encoder` | string，空 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_energy_threshold` | float，200 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_joiner` | string，空 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_language` | string，`zh` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_model_dir` | string，空 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_prefer_asr_channel` | bool，true | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_result_topic` | string，`/audio/asr` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `asr_tokens` | string，空 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `at_home_dist_m` | double，> 0，**必填** | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `audio_data_topic` | string，`/mic/cabin/audio` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `audio_detection_topic` | string，`/audio/detection` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `audio_event_topic` | string，`/audio/event` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `auth_mode` | AuthMode 枚举，`AUTH_MODE_NONE` | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [平台策略与测试](../03_autonomy/bridge/rpcs/12_integration_tests.md) |
| `auto_smooth_after_plan` | false（不生效） | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) |
| `auto_undock` | 由配置决定 | [自动回充](../03_autonomy/task/09_charging.md) |
| `ax_max` | 1.2 / -1.5 / double，1.2 / -1.5 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `ax_min` | 1.2 / -1.5 / double，1.2 / -1.5 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `ay_max` | double，1.2 / -1.5 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `ay_min` | double，1.2 / -1.5 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `az_max` | 2.5 / double，2.5 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `backend` | string，`onnx` / enum，`BACKEND_ONNX` / string，`onnx` / `cuda` | [感知使用指南](../03_autonomy/perception/04_usage.md) · [视觉检测](../03_autonomy/perception/07_vision_detection.md) · [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `backup_speed` | double，XML 0.55 / 0.20 / 5.0 | [单点导航树](../03_autonomy/task/navigator/04_navigate_to_pose.md) |
| `base_footprint_to_base_link` | 单位变换（两者重合） | [坐标变换（transform 域）](../03_autonomy/common/08_transform.md) |
| `base_frame` | string，`odom` / `base_link` / `base_link` / `odom` / string，`base_link` / `odom` | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `basic_layers` | repeated string，空 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `batch_size` | 2000 / int，2000 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `battery_stale_sec` | 5.0 s | [自动回充](../03_autonomy/task/09_charging.md) |
| `battery_state_topic` | `/battery_state` | [自动回充](../03_autonomy/task/09_charging.md) |
| `beta` | double，0.4 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `bt_loop_duration` | 10 ms（不生效） / int，10（不生效） / int，导航树 10（`BtDefaults`） / int，conf 10 ms（不生效） | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) · [行为树算法](../03_autonomy/task/navigator/02_bt_algorithms.md) |
| `cache_signal_time_sec` | int32，3 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `camera.pitch_deg` | float，0.0 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `camera_frame` | string，`camera_color_optical_frame` / string，`camera_depth_optical_frame` / `camera_depth_optical_frame` | [视觉检测](../03_autonomy/perception/07_vision_detection.md) · [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `camera_height_m` | double，非零时生效 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `camera_info_topic` | string / `/camera/depth/camera_info` | [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `capabilities` | 对外声明支持哪些能力 | [桥接参数配置](../03_autonomy/bridge/01_options.md) |
| `ceres_scan_matcher` | `occupied_space_weight` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `circle_nms_dist_threshold` | float，0.5 m | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `class_names` | repeated string，5 类 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `class_names_file` | 权重与类别名 / string，可空 | [感知基础任务](../03_autonomy/perception/10_base.md) |
| `clearing` | false | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `cmd_id` | 60 秒（`CommandIdempotencyCache` 构造参数） | [请求生命周期](../03_autonomy/bridge/grpc/03_rpc_lifecycle.md) |
| `cmd_vel_topic` | string，`/cmd_vel` | [自动回充](../03_autonomy/task/09_charging.md) |
| `collect_interval_sec` | double，1.0 | [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `collision_check` | bool，true | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `collision_cost_threshold` | double，253.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `collision_distance` | double，0.2 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `collision_radius_m` | double，> 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `collision_stop_distance` | double，0.1 | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `command_duration` | double，0.04 s | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `command_topic` | 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `conf_threshold` | double，按任务 | [感知基础任务](../03_autonomy/perception/10_base.md) |
| `confidence_threshold` | 0.25 / double，0.25 | [感知数学原理](../03_autonomy/perception/03_math.md) · [视觉检测](../03_autonomy/perception/07_vision_detection.md) |
| `config_directory` | string | [任务架构](../03_autonomy/task/05_architecture.md) |
| `config_path` | string，沙盘示例 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `control_period` | double，0.1 | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `control_rate_hz` | float，50 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `controller_budget` | double，0.02 s | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `controller_camera_frame` | 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `controller_frequency` | double，`charging.pb.txt` 50.0 / 50.0 / double，50.0 Hz | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `controller_image_topic` | 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `controller_options_file` | 触发开关 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `controller_plugin_libraries` | repeated string，空 | [插件系统](../03_autonomy/common/06_plugin_system.md) |
| `controller_plugins` | repeated string，`controller.pb.txt` 已登记 5 个 | [插件系统](../03_autonomy/common/06_plugin_system.md) |
| `cooldown_sec` | 60 s | [自动回充](../03_autonomy/task/09_charging.md) |
| `cost_scaling_dist` | double，0.6 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `cost_scaling_factor` | 仓库配置 12；代码缺省 10 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `cost_scaling_gain` | double，1.0 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `costmap.cost_scaling_factor` | double，12 | [NavFn 规划器](../03_autonomy/planning/03_navfn.md) |
| `costmap.inflation_radius` | double，0.25 | [NavFn 规划器](../03_autonomy/planning/03_navfn.md) |
| `costmap.lethal_cost_threshold` | int，65 | [NavFn 规划器](../03_autonomy/planning/03_navfn.md) |
| `costmap.resolution` | double，0.05 | [NavFn 规划器](../03_autonomy/planning/03_navfn.md) |
| `costmap_resolution_m` | double，非零时生效 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `cov_width` | double，0.0 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `critical_processes` | 5 条 | [系统控制](../03_autonomy/bridge/rpcs/06_system_api.md) |
| `cruise_speed_` | double，1.0 / `std::optional` 未设置 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `data_type` | 空 → `PointCloud2` | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `deadband_velocity` | double[3]，{0.0, 0.0, 0.0} / 3 元数组，`{0.0, 0.0, 0.0}` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `deceleration_max` | double，2.5 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `decomp_alg` | DecompAlg / double，`NONE` / 0.0 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `decomp_angle` | DecompAlg / double，`NONE` / 0.0 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `default_controller_id` | string，`navigator.pb.txt` 等 / `policy_controller` / string，`policy_controller` / string，conf `policy_controller` | [插件系统](../03_autonomy/common/06_plugin_system.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) |
| `default_goal_checker_id` | `goal_checker`（不生效） | [任务配置](../03_autonomy/task/04_configuration.md) |
| `default_planner_id` | string，见各模块 conf / `far_planner` / string，`far_planner` / string，conf `far_planner` | [模块 Server](../03_autonomy/common/05_module_servers.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) |
| `default_server_timeout` | 20000 ms（不生效） / int，20000（不生效） / int，20000（固定） / int，conf 20000 ms（不生效） | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) · [行为树算法](../03_autonomy/task/navigator/02_bt_algorithms.md) |
| `default_smoother_id` | `simple_smoother` / string，`simple_smoother` / string，conf `simple_smoother` | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) |
| `default_task_timeout_sec` | float，0 | [任务类型](../03_autonomy/task/03_task_types.md) |
| `default_tree_file` | string | [行为树引擎](../03_autonomy/task/navigator/03_bt_engine.md) |
| `depth_max_m` | double / double / int，非零时生效 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `depth_min_m` | double / double / int，非零时生效 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `depth_scale` | float，1000.0 / float，0.001 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `depth_stride` | double / double / int，非零时生效 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `depth_topic` | string / `/camera/depth/image_raw` | [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `desired_distance_m` | optional float / optional float，`FollowOptions`，未设置取实现默认 | [跟随命令](../03_autonomy/bridge/rpcs/08_follow_command.md) |
| `desired_linear_vel` | double，0.5 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `detections_topic` | string，`/perception/center_point/*` | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `disable_collision_checks` | bool，`VelocityOptions` / `RelativeOptions`，false / bool | [流式接口](../03_autonomy/bridge/rpcs/05_stream_api.md) · [遥控服务](../03_autonomy/bridge/rpcs/09_teleop_command.md) |
| `distance_bin_upper_limits` | repeated float，50 / 90 / 121 / 200 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `dock_approach_timeout` | double，30.0 / 30.0 / double，30.0 s | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `dock_backwards` | false / bool，由配置决定 | [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `dock_prestaging_tolerance` | double，0.5 / 0.5 / double，0.5 m | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `docking_threshold` | double，`plugins.simple` 0.05 | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) |
| `downsample_factor` | uint32，1 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `dt` | 控制周期，常用 0.05 s | [运动模型](../03_autonomy/prediction/06_motion_models.md) |
| `duration_seconds` | optional float，未设 | [查询接口](../03_autonomy/bridge/rpcs/04_query_api.md) |
| `edge_confirmation_votes` | uint32，1 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `edge_deletion_votes` | uint32，1 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `enable_asr` | bool，false | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `enable_autolink_action_servers` | true（不生效） / bool，true（不生效） | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) |
| `enable_cpu_monitor` | bool，全开（GPU/NTP 关） | [系统控制](../03_autonomy/bridge/rpcs/06_system_api.md) |
| `enable_direction` | bool，true | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `enable_exploration_nav_bridge` | bool，true / true | [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `enable_health_check` | bool，true / bool，配置 true / bool，配置 true（proto 未设时 false） / 链接的 gRPC 库必须有 `grpc::EnableDefaultHealthCheckService` | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `enable_metadata_interceptor` | bool，true | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [平台策略与测试](../03_autonomy/bridge/rpcs/12_integration_tests.md) |
| `enable_moving` | bool，true | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `enable_mrm_handler` | bool，false / bool，缺少时 false | [系统控制](../03_autonomy/bridge/rpcs/06_system_api.md) · [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `enable_opentelemetry` | bool，false | [平台策略与测试](../03_autonomy/bridge/rpcs/12_integration_tests.md) |
| `enable_prometheus` | bool，true | [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `enable_rate_limit` | bool，false | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [平台策略与测试](../03_autonomy/bridge/rpcs/12_integration_tests.md) |
| `enable_rgbd_exploration` | bool，true / true | [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `enable_search` | bool，true | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `enable_server_reflection` | bool，false / 编译期宏 `AUTONOMY_HAVE_GRPC_REFLECTION` / bool，默认关闭 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `enable_ssl_encryption` | bool，false / 证书与私钥可读 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `enabled` | bool，false / bool，true / true | [多层栅格地图](../03_autonomy/map/04_grid_map.md) · [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `encoder_in_feature_size` | uint32，9 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `encoder_path` | string，`models/base/*.onnx` | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `engine.backend` | 枚举，`BACKEND_ONNX` | [感知快速开始](../03_autonomy/perception/02_quickstart.md) |
| `engine.camera_frame` | string，`camera_color_optical_frame` / string，光心帧 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) |
| `engine.confidence_threshold` | float，0.25 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) |
| `engine.input_width` | uint32，640×640 / uint32，640 × 640 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) |
| `engine.max_detections` | uint32，100 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) |
| `engine.nms_iou_threshold` | float，0.7 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) |
| `escape_clearance_tolerance` | double，0.02 m / 可选 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `exclusive_navigation_tasks` | bool，false | [任务类型](../03_autonomy/task/03_task_types.md) |
| `execution_provider` | string，`cuda` / string，`onnx` / `cuda` | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `expected_scan_points` | size_t，0 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `explorer_backend` | string，`rgbd_tare` / `rgbd_tare` | [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `extrinsic_file` | string，默认空（`transform_options.proto`） / string，空 | [框架架构](../03_autonomy/common/03_architecture.md) · [模块 Server](../03_autonomy/common/05_module_servers.md) |
| `far_path_momentum_thred` | int，≥ 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `feedback` | string，`OPEN_LOOP` / string，`"OPEN_LOOP"` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `feedback_period_ms` | uint32，0 → 100 | [任务类型](../03_autonomy/task/03_task_types.md) |
| `fixed_frame` | `base_link` / `odom` / string，`base_link` / `odom` | [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `footprint.points` | repeated Point2D，四个 0.105 角点 / 四个角点 | [地图组件总览](../03_autonomy/map/02_map_components.md) · [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `frame_id` | string，`map` / string，空 / string，`camera` / string，`lidar` | [地图组件总览](../03_autonomy/map/02_map_components.md) · [多层栅格地图](../03_autonomy/map/04_grid_map.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `frame_topic` | string，`/perception/center_point/*` | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `frontier_cluster_tolerance_m` | double，> 0，缺省 1.0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `gamma` | 0.015 / double，0.015 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `gba_merge_size` | 10 / 5 | [Argus 激光–惯性 Voxel-SLAM](../03_autonomy/localization/06_argus.md) |
| `global_frame` | `map` / `base_link` / string，`map` | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) |
| `global_planner` | string，`astar_heat` | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `goal_adjust_radius` | double，2.0 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `goal_checker.path_length_tolerance` | double，0.35 | [检查器](../03_autonomy/control/02_checkers.md) |
| `goal_checker.plugin` | string，不参与选类 | [检查器](../03_autonomy/control/02_checkers.md) |
| `goal_checker.stateful` | bool，true | [检查器](../03_autonomy/control/02_checkers.md) |
| `goal_checker.xy_goal_tolerance` | double，0.1 | [检查器](../03_autonomy/control/02_checkers.md) |
| `goal_checker.yaw_goal_tolerance` | double，0.2 | [检查器](../03_autonomy/control/02_checkers.md) |
| `goal_dist_tol` | double，0.25 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `goal_heading_tolerance_radians` | optional float | [导航命令](../03_autonomy/bridge/rpcs/07_navigation_command.md) |
| `goal_position_tolerance` | double | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `goal_position_tolerance_meters` | optional float | [导航命令](../03_autonomy/bridge/rpcs/07_navigation_command.md) |
| `goal_reached_tolerance` | 0.20 m（不生效） / double，0.20（不生效） / double，0.10（常量） | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) · [行为树算法](../03_autonomy/task/navigator/02_bt_algorithms.md) |
| `goal_xy_tolerance` | double，0.25 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `goal_yaw_tol` | double，0.25 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `goal_yaw_tolerance` | double | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `grid_cell_size_m` | double，> 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `grid_nearby_radius` | int，> 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `ground_height_tol_m` | double，非零时生效 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `grpc` | 地址、端口、线程、平台开关、传输与安全 | [桥接参数配置](../03_autonomy/bridge/01_options.md) |
| `grpc.num_event_threads` | uint32，5 | [双队列与准入](../03_autonomy/bridge/grpc/02_dual_queue.md) |
| `grpc.num_grpc_threads` | uint32，5 | [双队列与准入](../03_autonomy/bridge/grpc/02_dual_queue.md) |
| `grpc.num_worker_threads` | uint32，0 → `max(2, n_event/2)` | [双队列与准入](../03_autonomy/bridge/grpc/02_dual_queue.md) |
| `gyro_bias` | double，0.0 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `gyro_variance` | double，1e-4 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `head_path` | string，`models/base/*.onnx` | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `heat_weight` | double，10.0 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `height` | int32，20 / 20 m / int，20 / 20（全局）、5 / 5（局部） | [地图组件总览](../03_autonomy/map/02_map_components.md) · [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `hg_alg` | HGAlg 枚举，`CONST` | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `hg_swaths` | int，3 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `hit_probability` | double，0.70 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `hold_on_failure` | bool，true | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `horizon` | double，8.0 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `horizon_fov_deg` | float，90 / 60 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `horizon_num` | uint32，5 / 3 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `horizon_steps` | int，40 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `horizontal_margin` | double，0.05 m / double，代码 0.05 / 部署 0.15 | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) · [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `host` | string，`127.0.0.1` | [桥接参数配置](../03_autonomy/bridge/01_options.md) |
| `hover_d_trigger` | double，1.5 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `how_many_corners` | Theta* / int32，8 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [Theta* 规划器](../03_autonomy/planning/05_theta_star.md) |
| `identity` | 机器人标识、型号、序列号、版本、车队与站点 | [桥接参数配置](../03_autonomy/bridge/01_options.md) |
| `imu` | IMU 安装位姿 | [坐标变换（transform 域）](../03_autonomy/common/08_transform.md) |
| `imu_topic` | string，`/imu` | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `infer_timeout` | double，1.0 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `inference_backend` | string，`onnx` | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `inflation` | double，0.25 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `inflation_cost_scaling_factor` | double，3.0 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `inflation_layer.cost_scaling_factor` | double，12 | [地图组件总览](../03_autonomy/map/02_map_components.md) |
| `inflation_layer.inflate_around_unknown` | bool，false | [地图组件总览](../03_autonomy/map/02_map_components.md) |
| `inflation_layer.inflate_unknown` | bool，false | [地图组件总览](../03_autonomy/map/02_map_components.md) · [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `inflation_layer.inflation_radius` | double，0.25 m | [地图组件总览](../03_autonomy/map/02_map_components.md) |
| `inflation_radius` | 仓库配置 0.25；代码缺省 0.55 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `initial_perception_timeout` | 5.0 / double，5.0 s | [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `initial_rotation` | bool，true | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `initial_rotation_tolerance` | double，0.75 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `input_height` | uint32，640×640 / uint32，各任务不同 / 640×640（engine 级） / detect、segment、pose 为 640；classify 为 224；obb 与 cityscapes 为 1024；depth 为 768 / uint32，640 × 640 / uint32，640 / 480 / int，640 / 640 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知数学原理](../03_autonomy/perception/03_math.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) |
| `input_width` | 640×640（engine 级） / detect、segment、pose 为 640；classify 为 224；obb 与 cityscapes 为 1024；depth 为 768 / uint32，640 / 480 / int，640 / 640 | [感知数学原理](../03_autonomy/perception/03_math.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) · [视觉检测](../03_autonomy/perception/07_vision_detection.md) |
| `instantaneous_cloud` | bool，false | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `iteration_count` | 2 / int，2 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `j_max` | double，5.0 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `jerk_weight` | double，10.0 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `k_delta` | double，1.0 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `k_phi` | double，2.0 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `keepalive_time_ms` | int32，0 → 关闭 / int32，0 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) |
| `keypose_connect_dist_m` | 被忽略 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `keypose_spacing_m` | double，> 0，**必填** | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `kind` | 选择解码分支 / enum，必填 | [感知基础任务](../03_autonomy/perception/10_base.md) |
| `lambda` | double，2.0 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `laser` | 雷达安装位姿 | [坐标变换（transform 域）](../03_autonomy/common/08_transform.md) |
| `laser_bins` | int，180 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `layers` | repeated string，空 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `length_x` | double，0 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `length_y` | double，0 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `local_diversification_ratio` | double，(0, 1]，缺省 0.9 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `local_diversification_seed` | uint64，缺省 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `local_path_optimization_iters` | int，0–64 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `local_survival_timeout` | 120 s（代码写死） / int，120（不生效） / int，120（黑板常量） | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) · [行为树算法](../03_autonomy/task/navigator/02_bt_algorithms.md) |
| `localization_queue_bytes` | size_t，32 MiB | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `localization_queue_size` | uint32，8 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `localization_topic` | string，`/localization/pose` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `localization_wait_timeout` | milliseconds，0 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `lookahead_dist` | double，0.6 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) · [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `lookahead_distance_m` | double，> 0，**必填** | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `lookahead_time` | double，1.5 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `loop_period_ms` | uint32，按树：导航 10、跟踪 20、遥操 50、建图与定位 100 | [行为树引擎](../03_autonomy/task/navigator/03_bt_engine.md) |
| `lost_timeout` | float，2.0 s | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `map_file` | string，空 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `map_frame` | `map` / `odom` / string，`map` / `map` / string，可选 | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) · [探索的感知侧](../03_autonomy/perception/12_exploration.md) · [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `map_resolution` | float / int32，0.5 m / 200 格 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `map_size` | Vector3d，(10, 10, 2) / float / int32，0.5 m / 200 格 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) · [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `mapping_maximum_voxels` | YAML double / int | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `mapping_resolution` | YAML double / int | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `mark_threshold` | int32，0 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `marking` | false | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `mask_threshold` | float，0.5 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `max_accel` | double[3]，{2.5, 0.0, 3.2} / 3 元数组，`{2.5, 0.0, 3.2}` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `max_angular_accel` | double，3.2 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `max_angular_speed` | double，同上 / double，1.0 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) · [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `max_angular_vel` | double，1.5 / double，1.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) · [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `max_consecutive_failures` | int，5 / 3 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `max_curv` | double，1.0 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `max_decel` | double[3]，{-2.5, 0.0, -3.2} / 3 元数组，`{-2.5, 0.0, -3.2}` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `max_depth` | float，0.1 / 6.0 / float，0.04 / 20.0 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `max_detections` | 100 / int，100 | [感知数学原理](../03_autonomy/perception/03_math.md) · [视觉检测](../03_autonomy/perception/07_vision_detection.md) |
| `max_diff_curv` | double，0.3 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `max_expansions` | int，80000 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `max_floor_step` | double，0.08 m / double，0.08 | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) · [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `max_hold_charge_sec` | 14400 s | [自动回充](../03_autonomy/task/09_charging.md) |
| `max_lateral_vel` | double，0.5 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `max_linear_accel` | double，1.5 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `max_linear_speed` | double（`VehicleOptions`），由底盘给出 / double，1.0 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) · [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `max_linear_vel` | double，0.5 / double，0.8 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) · [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `max_lookahead` | double，1.0 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `max_lookahead_dist` | double，0.9 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `max_obs_age` | double，6.0 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `max_obs_skew` | double，3.0 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `max_obstacle_height` | double，2.0 / 0 / 生效：缓冲先丢掉高点 / 无效：标记层仍在 2.0 处截断 | [代价地图](../03_autonomy/map/03_costmap2d.md) · [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `max_obstacle_points_for_constraints` | int | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `max_obstacle_points_for_encoder` | int | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `max_plan_search_dist` | double，5.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `max_point_in_voxel` | uint32，32 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `max_probability` | double，0.12 / 0.97 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `max_ray_length` | double，5.0 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `max_receive_message_bytes` | int32，0 → 100 MiB / int32，0 / int32，0（0 取 100 MiB，`kDefaultMaxMessageBytes`） | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `max_retries` | int32，3 / 3 | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `max_reverse_speed` | double，同上 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `max_robot_pose_search_dist` | double，8.0 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `max_send_message_bytes` | int32，0 → 100 MiB / int32，0 / int32，0（0 取 100 MiB） | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `max_solver_iter` | int，30 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `max_velocity` | double[3]，{0.50, 0.0, 2.5} / 3 元数组，`{0.50, 0.0, 2.5}` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `max_voxel_size` | uint32，40000 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `maximum_angular_speed` | optional float | [导航命令](../03_autonomy/bridge/rpcs/07_navigation_command.md) · [遥控服务](../03_autonomy/bridge/rpcs/09_teleop_command.md) |
| `maximum_bytes` | optional uint64，未设 | [查询接口](../03_autonomy/bridge/rpcs/04_query_api.md) |
| `maximum_cells` | uint64，2000000 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `maximum_cloud_points` | size_t，200000 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `maximum_connections` | uint32，24 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `maximum_feedback_age` | double，0.05 s / double，0.25 s / 可选 | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) · [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `maximum_image_pixels` | size_t，1920×1080 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `maximum_linear_deviation` | double，0.005 m | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `maximum_linear_speed` | optional float / double，0.4 m/s / 必填 | [导航命令](../03_autonomy/bridge/rpcs/07_navigation_command.md) · [遥控服务](../03_autonomy/bridge/rpcs/09_teleop_command.md) · [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `maximum_map_age` | double，1.0 s / 可选 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `maximum_nodes` | uint32，4096 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `maximum_payload_bytes` | size_t，64 MiB | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `maximum_position_error` | double，0.02 m / 0.05 rad | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `maximum_range` | double，0.1 / 30 m | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `maximum_scan_duration` | double，0.5 s | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `maximum_segment_duration` | double，0.1 s | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `maximum_segments` | unsigned，4096，上限 65536 | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `maximum_yaw_deviation` | double，0.005 rad | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `maximum_yaw_error` | double，0.02 m / 0.05 rad | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `maximum_yaw_rate` | double，0.8 rad/s / 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `mic_distance` | float（`microphone.proto`），由阵列决定 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `min_approach_linear_vel` | double，0.05 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `min_approach_linear_velocity` | double，0.05 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `min_depth` | float，0.1 / 6.0 / float，0.04 / 20.0 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `min_frontier_cluster_size` | int，> 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `min_linear_vel` | double，-0.2 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `min_lookahead` | double，0.25 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `min_lookahead_dist` | double，0.3 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `min_obstacle_height` | 0 / 生效：缓冲先丢掉低点，层默认 0 不会再拦回来 | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `min_probability` | double，0.12 / 0.97 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `min_ray_length` | double，0.5 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `min_velocity` | double[3]，{-0.50, 0.0, -2.5} / 3 元数组，`{-0.50, 0.0, -2.5}` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `minimum_braking_deceleration` | double，0.5 m/s² / 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `minimum_incremental_surface_gain` | double，[0, 1]，缺省 0.01 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `minimum_range` | double，0.1 / 30 m | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `minimum_stopped_duration` | double，0.002 m/s / 0.1 s | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `miss_probability` | double，0.35 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `missing_modality_grace` | double，0.0 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `missing_modality_policy` | string，`FAIL` | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `model_dt` | 0.05 s / double，0.05 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) · [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `model_id` | 指向 `models` 里的条目 / string，必填 | [感知基础任务](../03_autonomy/perception/10_base.md) |
| `model_path` | string，LingBot-Depth ViT-L/14 / string，`models/lingbot_depth_vitl14_640x480_t1610.onnx` / 权重与类别名 / string，必填 | [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) · [感知基础任务](../03_autonomy/perception/10_base.md) |
| `momentum_dist_m` | bool / double，启用时 > 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `momentum_distance` | double，0.5 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `momentum_thred` | int，≥ 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `momentum_threshold` | uint32，5 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `motion_filter` | `max_distance_meters` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `motion_model` | string，`DiffDrive` / string，`diff_drive` | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) · [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `movement_time_allowance` | double，300（整机）/ 20（模块）/ 30（探索）/ 10.0（代码兜底） / double，20（配置）/ 10（兜底） | [简单进度检查器](../03_autonomy/control/checker/04_simple_progress_checker.md) · [位姿进度检查器](../03_autonomy/control/checker/05_pose_progress_checker.md) |
| `mrm.cmd_vel_channel` | string，`/cmd_vel` | [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `mrm.emergency_stop_on_error` | bool，true | [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `multi_echo_laser_scan_topics` | `{ "/echoes_1" }` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `name` | string，空则 `grid_map` | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `names` | repeated string，空 | [查询接口](../03_autonomy/bridge/rpcs/04_query_api.md) |
| `near_goal_distance` | double，0.6 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `near_goal_speed_scale` | double，0.3 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `neural_encoder_model_path` | string，空 | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `nms_iou_threshold` | 0.7 / double，0.7 / double，须在 [0,1] | [感知数学原理](../03_autonomy/perception/03_math.md) · [视觉检测](../03_autonomy/perception/07_vision_detection.md) · [感知基础任务](../03_autonomy/perception/10_base.md) |
| `num_accumulated_range_data` | 10 | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `num_event_threads` | uint32，5 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `num_grpc_threads` | uint32，5 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `num_multi_echo_laser_scans` | 1 | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `num_polytopes` | int，3 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `num_segments` | int，4 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `num_tokens` | uint32，1610 | [感知使用指南](../03_autonomy/perception/04_usage.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `num_worker_threads` | uint32，0 / uint32，`max(2, num_event_threads/2)` / uint32，0 表示自动 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [异步 gRPC 框架](../03_autonomy/bridge/grpc/01_overview.md) |
| `number_of_retries` | int，XML 3 | [单点导航树](../03_autonomy/task/navigator/04_navigate_to_pose.md) |
| `observation_valid_for` | YAML double，(0, 5] 秒，0.75 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `obst_max_vel` | double，0.8 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `obstacle_layer.raytrace_max_range` | double，8（全局）、5（局部） | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `occupancy_grid_resolution` | double，0.05 m | [定位数学原理](../03_autonomy/localization/03_math.md) |
| `occupancy_probability` | double，0.80 | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `odom_duration` | double，0.1 / double，0.1 s（≤0 回落 0.1） | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `odom_frame` | `map` / `odom` / string，`odom` / `base_link` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) · [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `odom_topic` | string，`odom` / string，`"odom"` / `/odom` | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) · [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `open_loop` | bool，false | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `optional` | 需要显式声明，容易漏 | [框架综述](../03_autonomy/common/14_survey.md) |
| `origin` | Vector3d，(-5, -5, -1) | [ESDF 距离场](../03_autonomy/map/05_esdf.md) |
| `origin_z` | double，0.0 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `output_topic` | string，`/odometry/filtered` | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `path.poses` | 非空 | [跟随](../03_autonomy/perception/11_follow.md) |
| `path_handler.prune_distance` | double，1.5 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `path_length_tolerance` | double，配置 0.35 / 代码兜底 0.35 | [简单目标检查器](../03_autonomy/control/checker/01_simple_goal_checker.md) |
| `path_points` | int，20 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `path_search_window` | double，2.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `path_simplify_epsilon` | 0（不生效） | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) |
| `perception_topic` | string，`/perception/obstacles` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `planner_hz` | int，2 / 2 | [探索的感知侧](../03_autonomy/perception/12_exploration.md) |
| `planner_plugins` | repeated string，见 `planner.pb.txt` | [插件系统](../03_autonomy/common/06_plugin_system.md) |
| `planning_horizon` | int，10 | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `plugin_lib_path` | 空 / string，空 / string | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) · [行为树引擎](../03_autonomy/task/navigator/03_bt_engine.md) |
| `plugin_libraries` | string[] | [行为树引擎](../03_autonomy/task/navigator/03_bt_engine.md) |
| `point_cloud_points` | int，2048 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `point_cloud_range` | repeated double，±76.8 / −4…6 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `port` | uint32，5005 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) |
| `pose_graph` | `optimize_every_n_nodes`、`constraint_builder.min_score` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `position_tolerance_meters` | optional float，`RelativeOptions`，未设置取实现默认 | [流式接口](../03_autonomy/bridge/rpcs/05_stream_api.md) |
| `position_x` | double，0 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `position_y` | double，0 | [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `pp_alg` | PPAlg 枚举，`DUBINS` | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `prediction_horizon` | double，1.0 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `prefer_compressed` | bool，false | [查询接口](../03_autonomy/bridge/rpcs/04_query_api.md) |
| `prefer_final_rotation` | bool，true | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `preview_every_n` | uint32，1 / bool / uint32，true / 1 | [深度细化](../03_autonomy/perception/09_depth_estimation.md) · [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `preview_topic` | 可视化通道 / string，按任务 / string，`/perception/center_point/*` | [感知基础任务](../03_autonomy/perception/10_base.md) · [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `progress_checker.movement_time_allowance` | double，20 | [检查器](../03_autonomy/control/02_checkers.md) |
| `progress_checker.required_movement_radius` | double，0.10 | [检查器](../03_autonomy/control/02_checkers.md) |
| `prometheus_bind_address` | string，`0.0.0.0:9090` | [系统控制](../03_autonomy/bridge/rpcs/06_system_api.md) · [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `provide_odom_frame` | `true` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `prune_distance` | double，1.5 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `publish_health_snapshot` | bool，true | [系统控制](../03_autonomy/bridge/rpcs/06_system_api.md) · [系统域：监控、安全与 OTA](../03_autonomy/system/01_system_domain.md) |
| `publish_mask` | bool，true | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) |
| `publish_occupancy_grid` | `true` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `publish_preview` | bool，true / bool / uint32，true / 1 | [感知快速开始](../03_autonomy/perception/02_quickstart.md) · [深度细化](../03_autonomy/perception/09_depth_estimation.md) · [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `publish_tf` | bool，true | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `publish_voxel_map` | bool，false | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `radio_range` | float，5.0 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `rate_limit_burst` | uint32，注释值 50 | [平台策略与测试](../03_autonomy/bridge/rpcs/12_integration_tests.md) |
| `rate_limit_qps` | double，注释值 50 / double / double，`grpc` 配置，注释值 50 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [流式接口](../03_autonomy/bridge/rpcs/05_stream_api.md) |
| `raytrace_max_range` | 0 → 25.0 m | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `raytrace_min_range` | 0 | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) |
| `reaction_time` | double，0.1 s / 必填 | [原生命令校验](../03_autonomy/control/controller/09_native_exploration_io.md) |
| `realsense435i` | 前视 D435i，`0.3, 0, 0.1` | [坐标变换（transform 域）](../03_autonomy/common/08_transform.md) |
| `realsense455` | 另一颗 RealSense | [坐标变换（transform 域）](../03_autonomy/common/08_transform.md) |
| `reference_linear_speed` | double，0.5 | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `regulated_linear_scaling_min_radius` | double，0.90 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `regulated_linear_scaling_min_speed` | double，0.25 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `reorder_delay` | double，0.05 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `require_robot_id_metadata` | bool，false / bool，默认关闭 | [桥接参数配置](../03_autonomy/bridge/01_options.md) · [gRPC 服务端](../03_autonomy/bridge/04_grpc.md) · [处理器注册](../03_autonomy/bridge/grpc/07_handlers.md) |
| `required_movement_angle_` | double，0.5（成员变量，硬编码） | [位姿进度检查器](../03_autonomy/control/checker/05_pose_progress_checker.md) |
| `required_movement_radius` | double，0.10（整机与模块）/ 0.15（探索）/ 0.5（代码兜底） / double，0.10（配置）/ 0.5（兜底） | [简单进度检查器](../03_autonomy/control/checker/04_simple_progress_checker.md) · [位姿进度检查器](../03_autonomy/control/checker/05_pose_progress_checker.md) |
| `resolution` | double，0.05 m / double，0.05 / double，0 / double，0.1 | [地图组件总览](../03_autonomy/map/02_map_components.md) · [代价地图](../03_autonomy/map/03_costmap2d.md) · [多层栅格地图](../03_autonomy/map/04_grid_map.md) |
| `respeaker_extrinsics_path` | string，空 | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `resume_percent` | 95 | [自动回充](../03_autonomy/task/09_charging.md) |
| `retry_attempt_limit` | 3 / int，3 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `return_percent` | 20 | [自动回充](../03_autonomy/task/09_charging.md) |
| `revision` | 随路径下发的版本号 | [跟随](../03_autonomy/perception/11_follow.md) |
| `rgbd_pixel_stride` | unsigned，1；合法范围 1–32 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `robot_base_frame` | `map` / `base_link` / string，`base_link` | [任务配置](../03_autonomy/task/04_configuration.md) · [模块架构](../03_autonomy/task/navigator/01_architecture.md) |
| `robot_height` | double，0.60 m / double，未设置 | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) · [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `robot_kinematics` | string，`differential` | [NeuPAN 控制器](../03_autonomy/control/controller/05_neupan_controller.md) |
| `robot_radius` | double，0.20 m / double，0.22 / double，0.105 m / double，0.2（全局）、0.16（局部） | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) · [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) · [地图组件总览](../03_autonomy/map/02_map_components.md) |
| `rolling_window` | bool，false（全局）、true（局部） | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `rot_stopped_velocity` | double，0.25 硬编码 | [停止目标检查器](../03_autonomy/control/checker/03_stopped_goal_checker.md) |
| `rotate_to_heading_min_angle` | double，0.785 | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `rotation_scaling_factor` | double，0.5 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `rp_alg` | RPAlg 枚举 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `rush_home` | 只能为 false | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `sand_replan_period` | double，0.2 / double，0.1 s，上限 1.0 | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) · [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `sand_tracker` | string，空串 | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `scale_velocities` | bool，false | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `scheduler.allow_preemption` | optional bool，默认 true | [任务架构](../03_autonomy/task/05_architecture.md) |
| `scheduler.default_task_timeout_sec` | float，0 | [任务架构](../03_autonomy/task/05_architecture.md) |
| `scheduler.exclusive_navigation_tasks` | bool，false | [任务架构](../03_autonomy/task/05_architecture.md) |
| `scheduler.feedback_period_ms` | uint32，0 → 100 | [任务架构](../03_autonomy/task/05_architecture.md) |
| `score_thresholds` | repeated float，20 × 0.35 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `search_radius` | float，25 m / 45° | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `search_step_deg` | float，25 m / 45° | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `sensor_id` | string，空 | [查询接口](../03_autonomy/bridge/rpcs/04_query_api.md) |
| `sensor_ids` | repeated string，空 | [查询接口](../03_autonomy/bridge/rpcs/04_query_api.md) |
| `sensor_range_m` | double，0 表示用平台值 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `server_timeout_ms` | uint32，20000 | [行为树引擎](../03_autonomy/task/navigator/03_bt_engine.md) |
| `sg_alg` | SGAlg，`BRUTE_FORCE` | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `sg_angle` | double，0.0 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `sg_obj` | SGObjFunc，`N_SWATH_MOD` | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `simple_smoother.max_iterations` | 1000 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) |
| `simple_smoother.w_data` | 0.2 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) |
| `simple_smoother.w_smooth` | 0.3 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) |
| `skip_if_teleop` | 由配置决定 | [自动回充](../03_autonomy/task/09_charging.md) |
| `slowdown_radius` | double，1.5 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `smoother_plugins` | repeated string（不生效） | [插件系统](../03_autonomy/common/06_plugin_system.md) |
| `smoothing_frequency` | double，20.0 / double，20.0（≤0 时回落 20.0） | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `solver_type` | string，`ddp` | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `speech_recognition_topic` | string，`/speech_recognition` | [传感器、载具与语音](../03_autonomy/common/07_sensor_vehicle_audio.md) |
| `startup_support` | std::optional<StartupSupportRegion>，空 | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) |
| `stateful` | bool，配置 true | [简单目标检查器](../03_autonomy/control/checker/01_simple_goal_checker.md) |
| `static_layer.footprint_clearing_enabled` | bool，false | [地图组件总览](../03_autonomy/map/02_map_components.md) |
| `static_layer.lethal_cost_threshold` | int，65 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `static_layer.map_topic` | string，`/map` | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `static_layer.track_unknown_space` | bool，true | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `static_layer.transform_tolerance` | double，0.1 s | [地图组件总览](../03_autonomy/map/02_map_components.md) |
| `static_layer.trinary_costmap` | bool，true | [地图组件总览](../03_autonomy/map/02_map_components.md) · [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `stopped_velocity` | double，0.002 m/s / 0.1 s | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `submaps` | `num_range_data`、`resolution` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `submaps.num_range_data` | int，90 | [定位数学原理](../03_autonomy/localization/03_math.md) |
| `target_id` | string，`FollowRequest`，空 | [跟随命令](../03_autonomy/bridge/rpcs/08_follow_command.md) |
| `target_match_threshold` | float，0.5 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `target_radius` | float，0.3 m | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `target_type` | 枚举 `FollowTargetType`，`FollowRequest`，缺省 `UNKNOWN` | [跟随命令](../03_autonomy/bridge/rpcs/08_follow_command.md) |
| `temperature` | 0.22 / double，0.22 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `terminal_checking_interval` | Theta* / int32，5000 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [Theta* 规划器](../03_autonomy/planning/05_theta_star.md) |
| `terrain_corridor_radius` | double，0.6 | [FAR：增量可见性图规划器](../03_autonomy/planning/06_far_planner.md) |
| `time_allowance` | double，XML 0.55 / 0.20 / 5.0 / double，XML 0.6 / 3.0 | [单点导航树](../03_autonomy/task/navigator/04_navigate_to_pose.md) |
| `time_steps` | 48 / int，48 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `timeout_seconds` | optional float，`RelativeOptions` / `NavigateOptions`，未设置取实现默认 / optional float | [流式接口](../03_autonomy/bridge/rpcs/05_stream_api.md) · [导航命令](../03_autonomy/bridge/rpcs/07_navigation_command.md) |
| `tolerance` | NavFn、Dijkstra / double，0.1 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [NavFn 规划器](../03_autonomy/planning/03_navfn.md) · [Dijkstra 规划器](../03_autonomy/planning/04_dijkstra.md) |
| `topic` | 空 → 用 map 的键 / 结果通道 / string，按任务 | [障碍感知](../03_autonomy/perception/08_obstacle_perception.md) · [感知基础任务](../03_autonomy/perception/10_base.md) |
| `tracking_frame` | `imu_link` | [Cartographer 激光 SLAM](../03_autonomy/localization/07_cartographer/guide.md) |
| `traj_lifetime` | double，2.0 | [SANDO 控制器](../03_autonomy/control/controller/06_sando_controller.md) |
| `trans_stopped_velocity` | double，0.25 硬编码 | [停止目标检查器](../03_autonomy/control/checker/03_stopped_goal_checker.md) |
| `transform_tolerance` | double，0.1 / double，0.2 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) · [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `tsp_exact_max_nodes` | int，1–18 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `tsp_use_ortools` | 不支持 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `tsp_use_two_opt` | bool | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `turn_vel_` | double，1.0 / `std::optional` 未设置 | [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `uint16_depth_scale` | double，0.001 | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `undock_angular_tolerance` | double，0.05 / 0.05 / 0.05 / double，0.05 rad | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `undock_linear_tolerance` | double，0.05 / 0.05 / 0.05 / double，0.05 m | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `unknown_threshold` | int32，15 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `update_frequency` | double，5（全局）、10（局部） | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `use_astar` | NavFn / bool，false | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [NavFn 规划器](../03_autonomy/planning/03_navfn.md) |
| `use_collision_detection` | bool，false | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `use_cost_regulated_linear_velocity_scaling` | bool，true | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `use_final_approach_orientation` | NavFn、Dijkstra / bool，false | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [NavFn 规划器](../03_autonomy/planning/03_navfn.md) · [Dijkstra 规划器](../03_autonomy/planning/04_dijkstra.md) |
| `use_footprint_collision` | bool，false | [Policy 控制器](../03_autonomy/control/controller/07_policy_controller.md) |
| `use_frontier_points` | bool | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `use_line_of_sight_lookahead` | bool | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `use_momentum` | bool / double，启用时 > 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `use_realtime_priority` | bool，false | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `use_regulated_linear_velocity_scaling` | bool，true | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `use_rotate_to_heading` | bool，true | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `use_terrain_height` | bool | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `use_velocity_scaled_lookahead_dist` | bool，false | [RPP 控制器](../03_autonomy/control/controller/03_rpp_controller.md) |
| `v_angular_max` | double，1.0 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `v_linear_max` | double，0.5 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `v_linear_min` | double，0.1 | [Graceful 控制器](../03_autonomy/control/controller/01_graceful_controller.md) |
| `valid_for` | double，0.5 s | [探索任务的多传感器观测入口](../03_autonomy/perception/13_multisensor_observation.md) |
| `validation_budget` | double，0.005 s | [SanD 执行安全](../03_autonomy/control/controller/08_sand_execution_safety.md) |
| `vel_align` | float，6.0 / 6.0 / 6.0 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `velocity` | float，6.0 / 6.0 / 6.0 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `velocity_timeout` | double，1.0 / double，1.0 s（≤0 回落 1.0） | [速度平滑器](../03_autonomy/control/03_velocity_smoother.md) · [速度平滑器](../03_autonomy/control/smoother/01_velocity_smoother_impl.md) |
| `vertical_fov_deg` | float，90 / 60 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `vertical_margin` | double，0.05 m | [几何安全与目标适配](../03_autonomy/common/11_geometry_safety.md) |
| `vertical_num` | uint32，5 / 3 | [目标跟踪](../03_autonomy/perception/17_tracking.md) |
| `viewpoint_num_x` | int；`viewpoint_resolution_z_m` 为 double | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `viewpoint_resolution_m` | double，> 0 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `viewpoint_yaw_samples` | int，1–360 | [TARE 探索规划](../03_autonomy/planning/07_tare_exploration.md) |
| `voxel_size` | repeated double，0.32 / 0.32 / 10 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `vx_max` | 0.8 / 0.8 / -0.15 / double，0.8 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `vx_min` | -0.15 / 0.8 / -0.15 / double，-0.15 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `vx_std` | 0.12 / 0.12 / 0.35 / double，0.12 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `vy_max` | double，0.5 | [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `w_euc_cost` | Theta* / double，2.0 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [Theta* 规划器](../03_autonomy/planning/05_theta_star.md) |
| `w_heuristic_cost` | Theta* / double，1.0 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [Theta* 规划器](../03_autonomy/planning/05_theta_star.md) |
| `w_traversal_cost` | Theta* / double，1.0 | [规划器总览](../03_autonomy/planning/02_planner_algorithms.md) · [Theta* 规划器](../03_autonomy/planning/05_theta_star.md) |
| `wait_charge_timeout` | double，5.0 / 5.0 / double，5.0 s | [回充服务](../03_autonomy/bridge/rpcs/10_dock_command.md) · [任务配置](../03_autonomy/task/04_configuration.md) · [自动回充](../03_autonomy/task/09_charging.md) |
| `watchdog_timeout_seconds` | optional float，`VelocityOptions`，未设置取实现默认 / optional float | [流式接口](../03_autonomy/bridge/rpcs/05_stream_api.md) · [遥控服务](../03_autonomy/bridge/rpcs/09_teleop_command.md) |
| `weight_angular` | double，0.05 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `weight_linear` | double，0.1 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `weight_pos` | double，10.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `weight_terminal_pos` | double，50.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `weight_terminal_yaw` | double，20.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `weight_yaw` | double，5.0 | [NMPC 控制器](../03_autonomy/control/controller/04_nmpc_controller.md) |
| `wheel_timeout` | double，0.5 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `wheel_topic` | string，`/wheel/odometry` | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `wheel_velocity_variance` | double[3]，[0.0025]*3 | [里程计融合（平面 EKF）](../03_autonomy/localization/09_odometry_fusion.md) |
| `width` | int32，20 / 20 m / int，20 / 20（全局）、5 / 5（局部） / double，构造必填 | [地图组件总览](../03_autonomy/map/02_map_components.md) · [代价地图](../03_autonomy/map/03_costmap2d.md) · [覆盖作业规划（Fields2Cover）](../03_autonomy/planning/08_coverage_fields2cover.md) |
| `wz_max` | 2.2 / double，2.2 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `wz_std` | 0.35 / 0.12 / 0.35 / double，0.35 | [控制器总览](../03_autonomy/control/04_controller_algorithms.md) · [MPPI 控制器](../03_autonomy/control/controller/02_mppi_controller.md) |
| `xy_goal_tolerance` | double，配置 0.10 / 代码兜底 0.25 | [简单目标检查器](../03_autonomy/control/checker/01_simple_goal_checker.md) · [位置目标检查器](../03_autonomy/control/checker/02_position_goal_checker.md) · [停止目标检查器](../03_autonomy/control/checker/03_stopped_goal_checker.md) |
| `xy_goal_tolerance_buffer` | double，0.0（代码成员，无配置项） | [简单目标检查器](../03_autonomy/control/checker/01_simple_goal_checker.md) |
| `yaw_goal_tolerance` | double，配置 0.20 / 代码兜底 0.20 / double，字段存在但本实现不读 | [简单目标检查器](../03_autonomy/control/checker/01_simple_goal_checker.md) · [位置目标检查器](../03_autonomy/control/checker/02_position_goal_checker.md) |
| `yaw_norm_thresholds` | repeated float，0.3×4，行人 0.0 | [激光 3D 检测（CenterPoint）](../03_autonomy/perception/16_lidar_centerpoint.md) |
| `yaw_progress_rad_` | double，0.35（硬编码，无配置项） | [简单进度检查器](../03_autonomy/control/checker/04_simple_progress_checker.md) |
| `yaw_tolerance_radians` | optional float，`RelativeOptions`，未设置取实现默认 | [流式接口](../03_autonomy/bridge/rpcs/05_stream_api.md) |
| `z_resolution` | double，0.2 | [代价地图](../03_autonomy/map/03_costmap2d.md) |
| `z_voxels` | int32，10（上限 16） | [代价地图](../03_autonomy/map/03_costmap2d.md) |

## 通信（04_autolink）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `pending_queue_size` | uint32（`ReaderOption`），1 | [节点与通道](../04_autolink/02_node_channel.md) |
| `read_fifo` | bool，false | [节点与通道](../04_autolink/02_node_channel.md) |

## 消息（05_automsgs）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `controller_id` | 选控制器插件 | [导航与规划消息](../05_automsgs/08_nav_planning_msgs.md) |
| `goal_checker_id` | 选到达判定 | [导航与规划消息](../05_automsgs/08_nav_planning_msgs.md) |
| `path` | 要跟踪的路径 | [导航与规划消息](../05_automsgs/08_nav_planning_msgs.md) |
| `progress_checker_id` | 选进度判定 | [导航与规划消息](../05_automsgs/08_nav_planning_msgs.md) |
| `reserved` | 避免复用导致错位 | [消息集成](../05_automsgs/09_commsgs_integration.md) |

## 驱动（06_autodriver）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `backend` | string，无默认 | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |
| `chassis` | 底盘后端与运动学 | [模块概览与配置](../06_autodriver/02_overview.md) |
| `chassis.backend` | `stub` | [模块概览与配置](../06_autodriver/02_overview.md) |
| `chassis.enable` | `false` | [模块概览与配置](../06_autodriver/02_overview.md) |
| `chassis.locomotion` | `differential` | [模块概览与配置](../06_autodriver/02_overview.md) |
| `chassis.require_arm` | `false` | [模块概览与配置](../06_autodriver/02_overview.md) |
| `command_max_age_ms` | int，0 | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |
| `joy` | 手柄直连与使能按键 | [模块概览与配置](../06_autodriver/02_overview.md) |
| `joy.enable` | `true` | [模块概览与配置](../06_autodriver/02_overview.md) |
| `joy.enable_button` | `4` | [模块概览与配置](../06_autodriver/02_overview.md) |
| `locomotion` | string，`differential` | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |
| `max_linear_speed` | double，1.0 | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |
| `odom_period_ms` | int，20 | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |
| `sensors` | 相机、激光、雷达的多实例声明 | [模块概览与配置](../06_autodriver/02_overview.md) |
| `watchdog_ms` | int，200 | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |

## 仿真（07_autosim）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `articulated` | bool，按机型 | [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |
| `base_link_height` | string / float，`map` / 0.01 | [autosim](../07_autosim/06_autosim.md) |
| `block_motion` | bool，habitat 为 true，mujoco 与 gzsim 为 false | [autosim](../07_autosim/06_autosim.md) |
| `cmd_vel_type` | string，`twist_stamped` | [autosim](../07_autosim/06_autosim.md) |
| `control_hz` | float，50 / float，50.0 | [仿真中的数学](../07_autosim/03_math.md) · [autosim](../07_autosim/06_autosim.md) |
| `frame` | string，`laser_link` | [autosim](../07_autosim/06_autosim.md) |
| `gzsim.block_motion` | bool，false | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `gzsim.timestep` | float，0.004 s | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `habitat.path` | str，空 | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `map_frame` | string / float，`map` / 0.01 | [autosim](../07_autosim/06_autosim.md) |
| `max_angular` | float，0.5 / 1.0 | [autosim](../07_autosim/06_autosim.md) · [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |
| `max_angular_accel` | float，2.0 | [autosim](../07_autosim/06_autosim.md) |
| `max_linear` | float，0.5 / 1.0 | [autosim](../07_autosim/06_autosim.md) · [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |
| `max_linear_accel` | float，0.8 | [autosim](../07_autosim/06_autosim.md) |
| `max_linear_decel` | float，1.2 | [autosim](../07_autosim/06_autosim.md) |
| `mujoco.block_motion` | bool，false | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `mujoco.timestep` | float，0.002 s | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `noise` | float，0.0 | [autosim](../07_autosim/06_autosim.md) |
| `num_beams` | int，360 | [autosim](../07_autosim/06_autosim.md) |
| `odometry_noise` | float，0.0 | [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |
| `pyarrow` | 写不出 parquet，采集报错 | [数据采集与 LeRobot](../07_autosim/10_dataset.md) |
| `range_max` | float，0.1 / 30.0 | [autosim](../07_autosim/06_autosim.md) |
| `range_min` | float，0.1 / 30.0 | [autosim](../07_autosim/06_autosim.md) |
| `rate_hz` | float，15.0 | [autosim](../07_autosim/06_autosim.md) |
| `root_height` | float，按机型 | [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |
| `scenario.enabled` | bool，true | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `sensors.camera.depth_points_stride` | int，4 | [Gazebo Sim 与 MuJoCo 后端](../07_autosim/07_gzsim_mujoco.md) |
| `watchdog_sec` | float，0.5 / float，由调用方给 | [autosim](../07_autosim/06_autosim.md) · [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |
| `wheel_separation` | float，0.160 / float，0.160（turtlebot3_burger）/ 0.512（husky） | [autosim](../07_autosim/06_autosim.md) · [车辆抽象与舞台](../07_autosim/08_vehicle_stage.md) |

## 可视化（08_autoviz）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `argus` | 激光惯性 | [可视化概览](../08_autoviz/01_overview.md) |
| `argus_avia` | Voxel-SLAM（Avia） | [可视化概览](../08_autoviz/01_overview.md) |
| `argus_mid360` | Voxel-SLAM（Mid-360） | [可视化概览](../08_autoviz/01_overview.md) |
| `argus_traj` | 轨迹对照 | [可视化概览](../08_autoviz/01_overview.md) |
| `atlas` | 视觉 SLAM | [可视化概览](../08_autoviz/01_overview.md) |
| `cartographer` | 建图 | [可视化概览](../08_autoviz/01_overview.md) |
| `default` | 通用布局 | [可视化概览](../08_autoviz/01_overview.md) |
| `far_planner` | 探索 | [可视化概览](../08_autoviz/01_overview.md) |
| `manip` | 机械臂抓取 | [可视化概览](../08_autoviz/01_overview.md) |
| `navigation` | 导航调车 | [可视化概览](../08_autoviz/01_overview.md) |
| `radar` | 雷达 | [可视化概览](../08_autoviz/01_overview.md) |

## 机械臂（09_automanip）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `collision_detector` | string，`fcl` | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `ddp` | `ddp::LoadSettings` | [Bolza 上手与配置](../09_automanip/05_bolza_usage.md) |
| `enable_loopback` | bool，true（产品 conf） | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `execution_deviation_tolerance` | double，0.05 | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `execution_timeout_seconds` | int，30 | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `goal_joint_tolerance` | double，0.01 rad | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `goal_position_tolerance` | double，0.001 m | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `max_acceleration` | double，1.0 / 2.0 | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `max_velocity` | double，1.0 / 2.0 | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `mpc` | `mpc::LoadSettings` | [Bolza 上手与配置](../09_automanip/05_bolza_usage.md) |
| `pipeline_id` | string，`pilz` | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `planner_id` | string，`pilz_ptp` | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `planning_time_milliseconds` | int，2000 | [机械臂操作栈（automanip）](../09_automanip/01_manipulation.md) |
| `rollout` | `rollout::LoadSettings` | [Bolza 上手与配置](../09_automanip/05_bolza_usage.md) |

## 自动闭环（10_autoloop）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `buffer_sec` | double，30 | [数据闭环（autoloop）](../10_autoloop/01_autoloop.md) |
| `flush_period_sec` | double，1.0 | [数据闭环（autoloop）](../10_autoloop/01_autoloop.md) |
| `full_dump` | bool，false | [数据闭环（autoloop）](../10_autoloop/01_autoloop.md) |
| `localization_quality_floor` | double，0.3 | [数据闭环（autoloop）](../10_autoloop/01_autoloop.md) |
| `output_dir` | string，空 | [数据闭环（autoloop）](../10_autoloop/01_autoloop.md) |
| `require_version_tuple` | bool，配置决定 | [数据闭环（autoloop）](../10_autoloop/01_autoloop.md) |

## 评测（11_benchmark）

| 参数 | 默认值 | 定义页 |
|---|---|---|
| `humans.name` | 字符串，空 | [实验与评测平台（benchmark）](../11_benchmark/01_benchmark.md) |
| `planner.name` | 字符串，取自预设 | [实验与评测平台（benchmark）](../11_benchmark/01_benchmark.md) |
| `task.episodes` | 整数，1 | [实验与评测平台（benchmark）](../11_benchmark/01_benchmark.md) |
| `task.map` | 字符串，取自预设 | [实验与评测平台（benchmark）](../11_benchmark/01_benchmark.md) |
| `task.mode` | 字符串，由 `--mode` 给 | [实验与评测平台（benchmark）](../11_benchmark/01_benchmark.md) |
| `task.scenario` | 路径，空 | [实验与评测平台（benchmark）](../11_benchmark/01_benchmark.md) |
