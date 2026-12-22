# 06 · 话题（Autolink 通道）

逻辑键由 `Config.channel_map()` 映射到 YAML 中的通道字符串；Runner 按使能开关创建 writer。

| 相关 | 链接 |
|------|------|
| 配置 | [05](05_configuration.md) |
| Autoviz | [08](08_map_and_viz.md) |

---

## 1. 默认通道表

| 方向 | 逻辑键 | 默认通道 | 类型（概念） |
|------|--------|----------|--------------|
| 入 | `cmd_vel` | `/cmd_vel` | TwistStamped（可配置为 Twist） |
| 出 | `odom` | `/odom` | Odometry |
| 出 | `scan` | `/scan` | LaserScan |
| 出 | `points` | `/points` | PointCloud2（3D lidar） |
| 出 | `rgb` | `/camera/rgb/image_raw` | Image（rgb8） |
| 出 | `depth` | `/camera/depth/image_raw` | Image（32FC1） |
| 出 | `camera_info` | `/camera/camera_info` | CameraInfo |
| 出 | `depth_points` | `/camera/depth/points` | PointCloud2 |
| 出 | `topdown_rgb` | `/camera/topdown/image_raw` | Image（俯视 rgb8，可选） |
| 出 | `topdown_info` | `/camera/topdown/camera_info` | CameraInfo（可选） |
| 出 | `chase_rgb` | `/camera/chase/image_raw` | Image（第三人称跟随 rgb8，可选） |
| 出 | `chase_info` | `/camera/chase/camera_info` | CameraInfo（可选） |
| 出 | `imu` | `/imu` | Imu |
| 出 | `stereo_left_rgb` / `stereo_right_rgb` | `/camera/left\|right/image_raw` | Image（rgb8，可选） |
| 出 | `stereo_left_info` / `stereo_right_info` | `/camera/left\|right/camera_info` | CameraInfo（可选） |
| 出 | `range_0` … `range_n` | `/tof/*`、`/cliff/*` | Range（顺序同 `sensors.range.sensors`） |
| 出 | `joint_states` | `/joint_states` | JointState（可选） |
| 入 | `joint_command` | `/joint_commands` | JointState（可选） |
| 入 | `joint_trajectory` | `/arm_controller/joint_trajectory` | JointTrajectory（可选，automanip） |
| 入 | `gripper_trajectory` | `/gripper_controller/joint_trajectory` | JointTrajectory（可选，Panda 夹爪） |
| 入 | `object_pose` | `/autosim/object_pose` | TransformStamped（可选，搬运目标位姿） |
| 出 | `status` | `/autosim/status` | DiagnosticArray（可选） |
| 出 | `semantic` | `/camera/semantic/image_raw` | Image（rgb8 着色语义，可选） |
| 出 | `semantic_ids` | `/camera/semantic/instance_ids` | Image（mono16 实例 ID，可选） |
| 出 | `odom_path` | 由 `sensors.odom.path_channel` 指定 | Path（可选，累计轨迹） |
| 出 | `fov_marker` | `/camera/depth/fov` | Marker（可选，视锥可视化） |
| 出 | `surround_rgb_<name>` | `/surround/<name>/image_raw` | Image（六相机环视，可选） |
| 出 | `surround_info_<name>` | `/surround/<name>/camera_info` | CameraInfo（可选） |
| 出 | `surround_panorama` | `/surround/panorama` | Image（1920×960 等距柱状全景，可选） |
| 出 | `hunav_agents` | `/hunav/agents` | HuNavAgents（Isaac 动态人体，可选） |
| 出 | `tf` / `tf_static` | `/tf` `/tf_static` | TFMessage |
| 出 | `clock` | `/clock` | Time |
| 出 | `footprint` | `/footprint` | PolygonStamped |
| 出 | `map_grid` | `/map` | OccupancyGrid |
| 出 | `map_cloud` | `/overall/map` | PointCloud2（采样一次，缓存重发） |
| 出 | `robot_description` | `/robot_description` | String（URDF XML，有 urdf 时） |
| 出 | `gt_pose` | `/gt/pose` | PoseStamped（默认关） |
| 出 | `gt_odom` | `/gt/odometry` | Odometry（可选，与 `gt_pose` 同时间戳，`map -> base_link`） |

具体以当前 YAML 为准；改通道名后需保证全局唯一（`validate` 会查重）。

### 1.1 通道分层：六个核心 + 可选扩展

“六路通道”只描述最小闭环，不是全部能力。按用途分四层：

| 层 | 逻辑键 | 默认 | 用途 |
|----|--------|------|------|
| 核心闭环（6） | `cmd_vel` · `scan` · `odom` · `tf` / `tf_static` · `clock` · `rgb` / `depth` / `camera_info` | 开 | 控制器进、感知与定位出 |
| 感知扩展 | `points` · `imu` · `stereo_*` · `range_*` · `depth_points` · `semantic` / `semantic_ids` · `topdown_*` · `chase_*` · `surround_*` · `surround_panorama` | 按 YAML 开 | 标定、避障、环视、语义 |
| 控制扩展 | `joint_command` · `joint_trajectory` · `gripper_trajectory` · `object_pose` | 按 YAML 开 | 关节、夹爪、搬运目标 |
| 数据与诊断 | `joint_states` · `status` · `footprint` · `odom_path` · `fov_marker` | 按 YAML 开 | 可视化、频率与丢帧诊断 |
| 地图与真值 | `map_grid` · `map_cloud` · `gt_pose` · `gt_odom` | 按模式 | SLAM 验证与真值对照 |
| 场景扩展 | `hunav_agents` | 按场景 | Isaac 动态人体 |

最小可跑集合是核心六路；其余按机器人、场景或实验目标逐项打开。

`robot.cmd_vel_type` 默认 `twist_stamped`；设为 `twist` 时读取裸
`geometry_msgs/Twist`。七个机器人档案都订阅同一个 `/cmd_vel` 控制底盘；关节模型另有 `/joint_commands`、`/arm_controller/joint_trajectory` 与 `/gripper_controller/joint_trajectory` 三条输入，见第 4 节。

<!-- BEGIN generated: config-channels -->

以 `config/habitat.yaml` 为基线，只列新增、改名或缺失的逻辑键；完整默认表见第 1 节。

### 顶层配置

| 配置 | 与 `habitat.yaml` 的差异 |
|------|--------------------------|
| `fake.yaml` | `fov_marker=/camera/depth/fov`（新增） |
| `gzsim.yaml` | `fov_marker=/camera/depth/fov`（新增） |
| `habitat.yaml` | 基线 |
| `isaac.yaml` | 同 `habitat.yaml` |
| `manip_mujoco.yaml` | `joint_command=/joint_commands`（新增）、`joint_trajectory=/arm_controller/joint_trajectory`（新增）、`gripper_trajectory=/gripper_controller/joint_trajectory`（新增）、`joint_states=/joint_states`（新增）、`fov_marker=/camera/depth/fov`（新增） |
| `mujoco.yaml` | `fov_marker=/camera/depth/fov`（新增） |
| `test_arm_mujoco.yaml` | `joint_command=/joint_commands`（新增）、`joint_trajectory=/arm_controller/joint_trajectory`（新增）、`joint_states=/joint_states`（新增）、`fov_marker=/camera/depth/fov`（新增） |

### 机器人档案

机器人档案只列新增或改名的键；它们不是完整的导航栈，缺省键由 `_base.yaml` 或运行时补齐。

| 档案 | 与 `habitat.yaml` 的差异 |
|------|--------------------------|
| `google_robot.yaml` | `imu=/imu/data`、`stereo_left_rgb=/camera/left/image_raw`（新增）、`stereo_left_info=/camera/left/camera_info`（新增）、`stereo_right_rgb=/camera/right/image_raw`（新增）、`stereo_right_info=/camera/right/camera_info`（新增）、`range_0=/tof/right_1`（新增）、`range_1=/tof/right_2`（新增）、`range_2=/tof/right_back_1`（新增）、`range_3=/tof/right_back_2`（新增）、`range_4=/tof/left_1`（新增）、`range_5=/tof/left_2`（新增）、`range_6=/tof/left_back_1`（新增）、`range_7=/tof/left_back_2`（新增）、`range_8=/cliff/rear_right`（新增）、`range_9=/cliff/rear_left`（新增）、`joint_command=/joint_commands`（新增）、`status=/autosim/status`（新增）、`joint_states=/joint_states`（新增）、`chase_rgb=/camera/chase/image_raw`（新增）、`chase_info=/camera/chase/camera_info`（新增） |
| `husky.yaml` | `imu=/imu/data`、`status=/autosim/status`（新增）、`chase_rgb=/camera/chase/image_raw`（新增）、`chase_info=/camera/chase/camera_info`（新增） |
| `panda.yaml` | `imu=/imu/data`、`joint_command=/joint_commands`（新增）、`joint_trajectory=/arm_controller/joint_trajectory`（新增）、`gripper_trajectory=/gripper_controller/joint_trajectory`（新增）、`status=/autosim/status`（新增）、`joint_states=/joint_states`（新增） |
| `test_arm.yaml` | `imu=/imu/data`、`joint_command=/joint_commands`（新增）、`joint_trajectory=/arm_controller/joint_trajectory`（新增）、`status=/autosim/status`（新增）、`joint_states=/joint_states`（新增） |
| `turtlebot3_burger.yaml` | `imu=/imu/data`、`status=/autosim/status`（新增）、`chase_rgb=/camera/chase/image_raw`（新增）、`chase_info=/camera/chase/camera_info`（新增） |
| `unitree_g1.yaml` | `imu=/imu/data`、`joint_command=/joint_commands`（新增）、`status=/autosim/status`（新增）、`joint_states=/joint_states`（新增）、`chase_rgb=/camera/chase/image_raw`（新增）、`chase_info=/camera/chase/camera_info`（新增） |
| `unitree_go2.yaml` | `imu=/imu/data`、`joint_command=/joint_commands`（新增）、`status=/autosim/status`（新增）、`joint_states=/joint_states`（新增）、`chase_rgb=/camera/chase/image_raw`（新增）、`chase_info=/camera/chase/camera_info`（新增） |

<!-- END generated: config-channels -->

重新生成：`python3 scripts/gen_topics_doc.py`；`--check` 在测试里校验文档是否过期。

---

## 2. 时间与坐标系

| 约定 | 说明 |
|------|------|
| RGB / depth / CameraInfo | 同一 `header.stamp`（Runner 硬同步） |
| `gt_pose` / `gt_odom` | 同一仿真周期和时间戳，平面 x/y/yaw 一致；Odometry 为 `map -> base_link`，并包含 `base_link_height` |
| `/tf_static` | 时间戳固定为 `(0, 0)`（tf2 无时效静态边）；Atlas 对非零静态戳按 ≤100 ms 校验，Habitat 卡顿时否则会丢弃 `map→odom` |
| Fixed Frame（Autoviz） | `nav` 下用 `map` |
| 相机光学 | 深度点云可经 `optical_to_camera_link` 转到 `camera_link` |

---

## 3. 使能关系（简）

- `sensors.camera.enabled: false` 时不建 rgb/depth writer；可仅保留 `depth_points_channel`（Fake / Isaac 特例）。
- `sensors.topdown.enabled: true` 时建 `topdown_rgb` / `topdown_info`（机载俯视 RGB）。
- `sensors.chase.enabled: true` 时建 `chase_rgb` / `chase_info`（第三人称跟随；自动 instance URDF，仅 chase 帧可见）。
- `map.enabled && map.publish` 时建 `map_cloud`（`/overall/map`）；`map_grid`（`/map`）仅在 `mode: nav` 下创建（`slam` 留给 Atlas / Cartographer）。
- `lidar_3d.enabled` 才发 `/points`。
- `sensors.surround.enabled: true` 时建六路 `surround_rgb_*` / `surround_info_*`；`sensors.panorama.enabled: true` 时额外拼接 `/surround/panorama`。默认关闭：CPU 版 Habitat 每帧 640×360 RGB 约 2 s。
- `robot.gripper_trajectory.enabled: true` 时建夹爪轨迹读端；`object_pose` 读端仅在 `robot.manipulation` 场景启用。
- `robot.truth.enabled` 启用 `/gt/pose`；仅当 `robot.truth.odometry_channel` 非空时同时创建 `gt_odom` writer。

---

## 4. 关节与机器人专用通道

`sensors.stereo.enabled` 建左右目图像和 `camera_info`。右目 `P[3] = -fx × baseline_m`，符合校正立体惯例；左右图共用同一 `header.stamp`。

`sensors.range.enabled` 按 `sensors.range.sensors` 的书写顺序建 `range_0` … `range_n`，每个键对应一条 `sensor_msgs/Range`。Habitat-Sim 没有测距传感器，后端沿该坐标系 URDF `+x` 轴投射单条射线并跳过机器人自身碰撞体；无回波按 ROS 惯例报 `inf`。所有光束共用同一时间戳，按最慢的 `rate_hz` 节流。

`robot.joint_command.enabled` 建 `joint_command` 读端，`robot.joint_trajectory.enabled` 建 `joint_trajectory` 读端（automanip `/arm_controller/joint_trajectory`），`sensors.joint_states.enabled` 建 `joint_states` 写端。活动关节走 `/tf`，固定关节走 `/tf_static`，`/robot_description` 发布带相对 mesh 路径的 URDF XML。

`robot.gripper_trajectory.enabled` 建 `gripper_trajectory` 读端，走`/gripper_controller/joint_trajectory`，与机械臂轨迹分开跟踪，夹爪动作不会清掉机械臂目标。`/autosim/object_pose` 接收 `TransformStamped`，用于搬运场景把目标物放到指定位姿。Isaac HuNav 场景另发 `/hunav/agents`（`HuNavAgents`），与上述通道互不依赖。

`robot.status.enabled` 建 `status` 写端，默认发布 `/autosim/status`。消息包含每个数据流的
发布频率、丢帧、编码延迟和控制循环超时计数；当前 Autolink 缺少 `diagnostic_msgs` 时
会跳过该通道并打印警告。
