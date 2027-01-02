# gzsim

Gazebo Sim（兼容 `gz sim` Garden/Harmonic/Ionic/Jetty 与 `ign gazebo` Fortress）WorldBackend。

## 模块化架构

- [transport.py](transport.py)：`gz` / `ign` 版本自动探测、原生 Python `gz.transport` / `ignition.transport` RPC 与话题订阅、CLI 自动回退。
- [server.py](server.py)：Gazebo Sim 子进程生命周期、启动健康探测、日志与临时目录管理。
- [scene.py](scene.py)：SDF 构建与解析（支持嵌套位姿、旋转盒、圆柱体）、插件跨版本自动重写、动态障碍物模型注入、占据栅格与 Autoviz `scene_markers` 提取。
- [raycast.py](raycast.py)：零 Gazebo 依赖的高性能 `BoxRaycaster`（空间聚类宽相加速 + 相机局部射线缓存 + 向量化着色与语义输出 + 动态交通融合）。
- [sensors.py](sensors.py)：高内聚全传感器套件 `GzSensorSuite`，覆盖 `autosim` 全部传感器协议并在原生 Gazebo 话题与 `BoxRaycaster` 间透明切换：
  - 2D LiDAR（`laser_ranges` / `gz.msgs.LaserScan`）
  - 3D LiDAR（`lidar_points` / `gz.msgs.PointCloudPacked`）
  - RGB-D + 语义分割 + 深度点云（`color_depth` / `color_depth_semantic` / `sample_depth_points`）
  - 俯视相机（`render_topdown`）与追尾相机（`render_chase`）
  - 多目环视相机与 360°×180° 全景图（`render_surround`）
  - 校准双目相机（`stereo_observations`）
  - ToF / 悬崖 / 超声波锥形测距（`range_observations`）
  - 原生 IMU / Odometry 回读（`read_imu`）
  - 关节状态与位置控制（`joint_states` / `joint_velocities` / `set_joint_positions`）
- [world.py](world.py)：薄编排层 `GzsimWorld`，组合上述模块实现 `WorldBackend` 协议（支持运动学模式与 `physics_drive: true` 差速物理驱动 + 6-DoF 位姿回读）。
- **3D SLAM & 导航支持**：
  - 射线原点与 URDF `laser_link` / `lidar_link` / `camera_link` 外参严格对齐，与 `/tf_static` 一致。
  - 原生 `PointCloudPacked` 支持读取 `ring` 字段及俯仰角反算 `ring`，适配 FAST-LIO2 / LIO-SAM / Cartographer 3D。
  - 开启 `gzsim.physics_drive: true` 时自动构建非静态差速车 + `DiffDrive` 插件，转发 `/cmd_vel` 并回读 6-DoF 物理里程计。

## 启动示例

```bash
python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav
```
