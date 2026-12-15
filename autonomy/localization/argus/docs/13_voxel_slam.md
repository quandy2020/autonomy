# Voxel-SLAM 管线（Argus）

无 ROS 的 Voxel-SLAM LIO，入口 `autonomy.localization --localization_mode=argus`。实现集中在 `argus/frontend/lidar/voxel_slam/`，编排 `app/voxel_slam_system.cpp` + `argus_node.cpp`。

| 模块 | 路径 |
|------|------|
| 状态 / 点协方差 | `frontend/lidar/imu/imu_state` · `map/voxel/point_var` · `point_cov` |
| 体素键 / 点簇 | `map/voxel/voxel_key` · `point_cluster` |
| 下采样 / 地图 | `map/voxel/downsample`（含负坐标 bin、`<500` 减半）· `map_ops` |
| IMU 预积分 / EKF / 初始化 | `imu_preintegration` · `imu_ekf` · `initialization` |
| KdTree 里程计 | `frontend/lidar/odometry/` |
| 滑窗八叉树 / LI-BA / HBA | `sliding_octree` · `lidar_factor` · `li_ba_optimizer` · `hierarchical_ba` |
| 回环 / 多 session | `scan_pose` · `gtsam_pgo` · `normal_icp` · `triangle_descriptor` |
| 编排 | `voxel_slam` · `voxel_slam_system` · `argus_node` |
| 同步 | `sensor/sensor_sync`（IMU>4、`imu_last>pcl_end`、丢 `curvature>0.11`） |

## 对齐进度

相对上游 `Voxel-SLAM/src/voxelslam.cpp`（不含 ROS/PCL 发布、Foxglove Decay 叠图）：

- IMU 中点 `0.5(a1+a2)*scale-ba`，噪声 `σ²dt²`，扫描末端外推；`imupre_scale_gravity` 仅首次 IMU_init
- LocalBA 首帧 15-DoF 硬钉；只写回 `x_curr.R/p`（`g_update==2` 时写 `g`）；Recut 只 `feat_map_slide_`
- MotionInit：`eigvalue[0]<15` 失败；成功后对同一 `voxhess` 再跑一次非重力 LI-BA
- loop_update：先拷 `buf_lba2loop`（避免嵌套锁）、`mp[i]=i`、切 buf + 最近 5 关键帧；PGO 用插入时 `odom_R/p`
- BTC 地面默认；GBA 窗 `10/5`；submap 下采样 `voxel_size/8`；`/finish` 一次 HBA 且图无回环边
- 多会话 `reset_flag`：LIO 只清滑窗 + swap `buf_lba2loop`；归档 `history_kfsize_=0`

PGO：默认 `ARGUS_USE_GTSAM=ON` 走 **GTSAM ISAM2**；无 GTSAM 回退 `PoseGraph`。可视化走 Foxglove latest-only，不叠 Decay。
