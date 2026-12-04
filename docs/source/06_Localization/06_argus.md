# 6. Argus 激光–惯性 Voxel-SLAM

Argus 是仓库内的激光–惯性里程计后端：`ArgusNode` 订阅 `/imu` 与 `/points`，由 Voxel-SLAM 做纯 LIO。图像不参与估计，`--argus_image_topic` 仍被接受但不消费。进程开关 `--localization_mode=argus`，配置固定写 `pipeline: voxel_slam`。

适合 IMU + 点云为主的场景；Oxford Spires、HILTI 与 AutoSim 都有配套配置。完整步骤（数据转换、回放、验收口径与故障排查）见源码树 [05_argus.md](../../../autonomy/localization/docs/05_argus.md)。

## 输入 / 输出

| 方向 | 话题 | 说明 |
|------|------|------|
| 入 | `/imu`、`/points` | 必须；帧名与外参要和 yaml 一致 |
| 入 | `/camera/rgb/image_raw` | 可选，当前不参与估计 |
| 出 | `/argus/odometry` | 当前位姿 |
| 出 | `/argus/trajectory` | 估计轨迹（显示缓冲有上限，验收用落盘文件） |
| 出 | `/argus/cloud_map` | 世界系体素地图（节点默认 leaf 0.25 m） |
| 出 | `/argus/cloud_registered` | 当前帧（已变到 map） |
| 出 | `/tf` | `map → odom`、`map → imu_link`、`imu_link → laser_link` |

## 启动

```bash
source /workspace/autonomy/install/setup.bash
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export LD_LIBRARY_PATH="/workspace/autonomy/build/autonomy/lib:/workspace/autonomy/install/autonomy/lib:${LD_LIBRARY_PATH:-}"
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
autolink launch start localization_argus.launch
```

`LD_LIBRARY_PATH` 必须 build 在前：install 里的旧 `libautonomy_localization.so` 会在选 Argus 后端时 `free(): invalid size`。

在仓库根直接 `autolink launch start localization_argus.launch` 会报 `Cannot find launch file`。留在仓库根时传入绝对路径，或 `export AUTOLINK_LAUNCH_PATH=/workspace/autonomy/src/autonomy/autonomy/localization/launch`。

AutoSim Habitat（仿真与 Argus 分开起）：

```bash
cd /workspace/autonomy
BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy \
  src/autonomy/autosim/scripts/run.py sim

cd /workspace/autonomy/src/autonomy
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
autolink launch start localization_argus_autosim.launch
```

需要最终轨迹时用前台命令，不要用 `autolink launch stop`：它的停止期限约 3 秒，会截断 Oxford 十几秒起步的 GBA 收尾。

```bash
autonomy.localization --localization_mode=argus \
  --argus_config=autonomy/localization/argus/config/datasets/voxel_slam_oxford.yaml \
  --argus_imu_topic=/imu \
  --argus_lidar_topic=/points
```

## 配置

| 场景 | 配置 |
|------|------|
| Oxford Spires | `argus/config/datasets/voxel_slam_oxford.yaml` |
| HILTI Site3-01/02/04 | `argus/config/datasets/voxel_slam_hilti.yaml` |
| HILTI Site3-03 | `argus/config/datasets/voxel_slam_hilti_site3_03.yaml` |
| HILTI Site1-04 | `argus/config/datasets/voxel_slam_hilti_site1.yaml` |
| AutoSim | `argus/config/voxel_slam_autosim.yaml` |

`pipeline: voxel_slam` 下只有 `voxel/*` 与 `initialization/min_imu_samples`、`initialization/gravity_magnitude` 生效；`local_mapping/window_size` 与 `initialization/max_accel_variance` 不被 voxel 路径读取。

Oxford 与 HILTI 默认开启回环、全局 BA 与局部 BA；AutoSim 默认关闭。顶层 GBA 轮数按序列长度自适应：不足 4500 帧两轮，达到 4500 帧四轮，没有配置项。

## 和 Atlas 怎么选

两者都能做 LIO，同一机器人上**只起一个**定位后端。Argus 使用 Voxel-SLAM（体素地图、回环与全局 BA），话题为 `/argus/*`；Atlas 使用其 yaml mission 与 `/atlas/*` 话题。按现有数据与验收链路选型即可。

## 常见坑

| 现象 | 先查 |
|------|------|
| `free(): invalid size` | `LD_LIBRARY_PATH` 是否 build 在前 |
| `Cannot find launch file` | cwd 或 `AUTOLINK_LAUNCH_PATH` |
| 收尾被截断、没有 `GBA finish` | 是否用了 `autolink launch stop` |
| 退出码非零、无最终轨迹 | 初始化、GBA 或写盘失败 |
| 轨迹只有几十个点 | 用了 `/argus/trajectory` 订阅缓存，改用落盘文件 |
| 无里程计 | IMU / 点云话题、外参与时间同步 |
| TF 与 planning 不一致 | `map` / `base_link` 全栈 conf |

## 源码位置

`autonomy/localization/argus/` · `argus_node.*` · `launch/localization_argus*.launch` · `argus/config/`
