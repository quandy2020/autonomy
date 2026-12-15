# 5. Argus 激光–惯性 Voxel-SLAM

`ArgusNode` 订阅 `/imu` 与 `/points`，交给 Voxel-SLAM 做纯 LIO；图像不参与估计，`--argus_image_topic` 仍被接受但不消费。后端开关为 `--localization_mode=argus`，配置固定写 `pipeline: voxel_slam`。

三条硬约束：

- **每个模块单独起**，不要合进同一条 launch。
- `localization_argus.launch` 与 `localization_argus_autosim.launch` **不要同时开**。
- **KITTI 双目不要接 Argus**。

本页覆盖 Oxford Spires、HILTI、Livox Mid360、Livox Avia 与 AutoSim。环境见 [02_setup.md](02_setup.md)，数据下载见 [03_datasets.md](03_datasets.md)；库与离线 replay 见 [Argus README](../argus/README.md)、[Voxel-SLAM](../argus/docs/13_voxel_slam.md)。

## 0. 速查

### 0.1 五条链路

| | Oxford Spires | HILTI | Livox Mid360 | Livox Avia | AutoSim |
|--|--|--|--|--|--|
| 数据 | record / raw 发布器 | bag 转 record | `jungle_challenge` bag 转 record | `compus_elevator` bag 转 record | Habitat `BACKEND=habitat MODE=slam` |
| 启动 | `autonomy.localization` 前台（§1.1） | 同左（§2.3） | `localization_argus_mid360.launch`（§2.5） | `localization_argus_avia.launch`（§2.6） | `localization_argus_autosim.launch`（只起定位） |
| 配置 | `config/datasets/voxel_slam_oxford.yaml` | `config/datasets/voxel_slam_hilti*.yaml` | `config/datasets/voxel_slam_mid360.yaml` | `config/datasets/voxel_slam_avia.yaml` | `config/voxel_slam_autosim.yaml` |
| 点云 / IMU | `/points` `lidar_link` | 以 bag 为准 | `/livox/lidar` `/livox/imu` | `/livox/lidar` `/livox/imu` | `/points` `laser_link` |
| 真值 | `/gt`（50 ms 关联） | 离散检查点 | 无 | 无 | 仿真真值 |
| 典型时长 | 数百秒到数分钟 | 数十秒到数分钟 | ~120 s，开袋即高速 | ~694 s，电梯内反复重启 | 视遥控而定 |

### 0.2 路径约定

- **仓库根** `/workspace/autonomy`：AutoSim、`run.sh`、`autoviz`，以及相对 `src/autonomy/...` 的配置路径。
- **源码包根** `/workspace/autonomy/src/autonomy`：`autolink launch start xxx.launch` 的工作目录。在仓库根直接 start 会报 `Cannot find launch file`，除非设置 `AUTOLINK_LAUNCH_PATH`。

### 0.3 Argus 终端环境

`SpaceHero` 里 **Argus 那个终端**先做：

```bash
source /workspace/autonomy/install/setup.bash
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export LD_LIBRARY_PATH="/workspace/autonomy/build/autonomy/lib:/workspace/autonomy/install/autonomy/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/workspace/autonomy/src/autonomy:/workspace/autonomy/install/autonomy/python:/workspace/autonomy/install/autonomy/lib/python:${PYTHONPATH:-}"
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
```

`LD_LIBRARY_PATH` 必须 **build 在前**。install 里的旧 `libautonomy_localization.so` 会在选 Argus 后端时 `free(): invalid size`。

留在仓库根起 launch 时，单独指定 launch 目录：

```bash
export AUTOLINK_LAUNCH_PATH=/workspace/autonomy/src/autonomy/autonomy/localization/launch
```

### 0.4 启动前检查

| 检查项 | 判据 |
|--|--|
| 库顺序 | `LD_LIBRARY_PATH` 中 build 在 install 之前 |
| 配置存在 | `--argus_config` 指向具体 yaml，不用目录 |
| 话题 | `/imu`、`/points` 有数据；帧名与 yaml 外参一致 |
| 输出目录 | `trajectory_path` 指向已存在的目录，用绝对路径 |
| 上一轮已退 | 上一轮回放结束、定位正常退出后再开新目录 |

## 1. 跑 Oxford Spires

Oxford Spires：IMU + 3D 激光。优先播已转换的 sibling `.record`（`/points`、`/imu`、`/gt` PoseStamped）。容器 `/data` 须挂到宿主机 Oxford 根（`.../datasets/Oxford/sequences/`）；若 `/data` 不是这块盘，用仓库副本（相对仓库根）`src/autonomy/data/records/oxford/`。

| 模块 | 终端 | cwd | 命令 |
|------|------|-----|------|
| Argus | 1 | 独立输出目录 | `autonomy.localization`（见 §1.1） |
| 回放 | 2 | 见命令 | `autolink recorder play` 或 `python3 -m autonomy.tools.datasets publish` |
| Autoviz | 3 | 仓库根 | `./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz` |

### 1.1 启动定位

按 §0.3 设置库路径，在独立输出目录中前台启动定位。看到 `ArgusNode started` 后再播：

```bash
pkg=/workspace/autonomy/src/autonomy
export AUTONOMY_PATH="$pkg"
export AUTOLINK_PATH="$pkg/autolink"
run_dir=$(mktemp -d /tmp/argus-oxford.XXXXXX)
printf 'Argus output: %s\n' "$run_dir"
cd "$run_dir"
autonomy.localization --localization_mode=argus \
  --argus_config="$pkg/autonomy/localization/argus/config/datasets/voxel_slam_oxford.yaml" \
  --argus_imu_topic=/imu --argus_lidar_topic=/points
```

回放结束并排空队列后，在定位终端按一次 Ctrl-C。等 `GBA finish`、写入 `trajectory.tum` 并返回 shell，再评估最终轨迹。`autolink launch stop` 的强制停止期限约 3 秒，会截断十几秒起的 Oxford 收尾；需要最终轨迹的验收一律用前台命令。

### 1.2 回放 record

```bash
# /data 已挂 Oxford：
autolink recorder play -a -r 1.0 -f \
  /data/Oxford/sequences/2024-03-12-keble-college-02/2024-03-12-keble-college-02.record

# 否则（仓库根）：
cd /workspace/autonomy
autolink recorder play -a -r 1.0 -f \
  src/autonomy/data/records/oxford/2024-03-12-keble-college-02.record
```

`--rate 1.0` 为数据集实时；Keble 02 约三千帧、5 min。不要 `--loop`。冒烟时 record 用 `-r 2.0`。

### 1.3 从 raw 发布

没有 record 时直接发布原始数据（`--no-image` 与当前 LIO 一致）：

```bash
/usr/bin/python3 -m autonomy.tools.datasets info \
  --dataset spires \
  --path /data/Oxford/sequences/2024-03-12-keble-college-02

/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset spires \
  --path /data/Oxford/sequences/2024-03-12-keble-college-02 \
  --rate 1.0 \
  --no-image
```

冒烟加 `--max-frames 400`。raw 发布默认带 `/gt/odometry` 与 `/gt/path`（`--no-gt` 可关）；record 真值是 `/gt`。

真值使用 `processed/trajectory/gt-tum.txt`。`vilens-slam-tum.txt`、`hba-tum.txt` 及其副本是估计参考轨迹，不能作为 `/gt` 或精度验收真值；旧 record 的 `/gt` 若来自这些文件，需要重新转换后再评估。

### 1.4 重建 record

在源码包根执行，输出到已存在的独立目录：

```bash
sequence=/data/Oxford/sequences/2024-03-12-keble-college-02
record=/path/to/existing/output/keble-02.record
python3 - "$sequence" "$record" <<'PYTHON'
from pathlib import Path
import sys
from autonomy.tools.rosbag.oxford_spires_converter import OxfordSpiresConverter

sequence, record = map(Path, sys.argv[1:])
print(OxfordSpiresConverter().convert_sequence(sequence, record, compress="lz4"))
PYTHON
python3 -m autonomy.tools.rosbag info "$record"
```

对照 `raw/lidar-clouds` 和 `raw/imu.csv` 的输入数，检查 record 的 `/points`、`/imu` 与 `complete: True`。输入截断或写入失败时，不发布本次新 record；已有转换结果仍保留。序列无 `processed/trajectory/gt-tum.txt` 时，只验证回放完整性。

### 1.5 可视化

```bash
cd /workspace/autonomy
./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz
```

若提示没有该文件，多半是系统 Qt 低于 6.4 跳过了编译；二进制应在 `build/autonomy/bin/autoviz`。Fixed Frame 用 `map`；校园尺度把视距拉大；原始 `/points` 会盖住地图，核轨迹时关掉 LidarScan。开头若干帧做 IMU / MotionInit。

| 显示 | 话题 | 含义 |
|------|------|------|
| ArgusCloudMap | `/argus/cloud_map` | 全会话关键帧 + 当前体素（电梯重置 / 回环后仍保留） |
| ArgusCloudRegistered | `/argus/cloud_registered` | 当前帧（已变到 map） |
| ArgusTrajectory | `/argus/trajectory` | 估计轨迹 |
| GroundTruthPose | `/gt` | record 真值 |
| GroundTruthPath | `/gt/path` | raw 发布器真值 |
| ArgusOdometry | `/argus/odometry` | 当前位姿 |
| LidarScan | `/points` | 原始雷达（Oxford：`lidar_link`；AutoSim：`laser_link`） |

### 1.6 精度评估

估计从原点起步，GT 在测绘系，必须先做 SE3 对齐再报 RMSE。历史结果不能代替当前代码验收；报告须记录真值路径、覆盖范围、重置次数与关联阈值。

可复现的最小评估（估计与真值同为 TUM，先按 50 ms 关联，再做一次 Umeyama SE3，不拟合尺度/时间）：

```python
import numpy as np
est = np.loadtxt('trajectory.tum')
gt = np.loadtxt('gt-tum.txt')
est = est[np.argsort(est[:, 0])]
gt = gt[np.argsort(gt[:, 0])]
j = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 0, len(gt) - 1)
prev = np.maximum(j - 1, 0)
j = np.where(np.abs(gt[prev, 0] - est[:, 0]) < np.abs(gt[j, 0] - est[:, 0]), prev, j)
keep = np.abs(gt[j, 0] - est[:, 0]) <= 0.05
x, y = est[keep, 1:4], gt[j[keep], 1:4]
xc, yc = x - x.mean(0), y - y.mean(0)
u, s, vt = np.linalg.svd(xc.T @ yc)
cor = np.eye(3)
cor[-1, -1] = np.linalg.det(vt.T @ u.T)
r = vt.T @ cor @ u.T
t = y.mean(0) - r @ x.mean(0)
err = np.linalg.norm((r @ x.T).T + t - y, axis=1)
print('matched', len(x), 'rmse_m', float(np.sqrt(np.mean(err ** 2))), 'mean_m', float(err.mean()))
```

估计与真值坐标系不一致时（例如 HILTI 的 IMU 与测量尖端），先按标定把估计换到真值坐标系再对齐；`evaluate_hilti_survey.py` 用的是同一套逻辑。

### 1.7 离线文本 replay（不经 Autolink）

```text
dataset/
  imu.txt
  scans.txt
  scans/000000.txt
```

格式见 [argus/config/datasets/README.md](../argus/config/datasets/README.md)。bag 可先用 `argus/app/tools/convert/rosbag_to_voxel_slam.py`。在 Argus 构建目录：

```bash
./build/app/replay --config config/voxel_slam_default.yaml \
  --dataset /path/to/dataset --output /path/to/output
```

## 2. 跑 HILTI

HILTI 原始话题为 `/hesai/pandar` 与 `/alphasense/imu`，用同一套 `autonomy.tools.rosbag` 工具及 `hilti` 预设转成 `/points`、`/imu`。转换在宿主机执行；估计与 record 回放使用 Autolink，不依赖 ROS 节点。

### 2.1 bag 转 record

```bash
cd /home/quandy/workspace/github/autonomy/src/autonomy
export PYTHONPATH="${PWD}:${PYTHONPATH:-}"
hilti_data=/media/quandy/0d708864-2623-44e1-8e26-435b41edea212/datasets/slam/HILTI
hilti_records=/path/to/writable/hilti_records
mkdir -p "$hilti_records"
/usr/bin/python3.12 -m autonomy.tools.rosbag convert \
  "$hilti_data/site3_handheld_1.bag" \
  "$hilti_data/site3_handheld_2.bag" \
  "$hilti_data/site3_handheld_4.bag" \
  "$hilti_data/site1_handheld_4.bag" \
  --preset hilti --compress lz4 -o "$hilti_records"
/usr/bin/python3.12 -m autonomy.tools.rosbag info \
  "$hilti_records/site3_handheld_1.record" \
  "$hilti_records/site3_handheld_2.record" \
  "$hilti_records/site3_handheld_4.record" \
  "$hilti_records/site1_handheld_4.record"
```

`info` 必须显示 `complete: True`。四条实录的点云 / IMU 计数：
`site3_handheld_1` 972 / 38,811，`site3_handheld_2` 1,482 / 58,940，
`site3_handheld_4` 1,069 / 42,691，`site1_handheld_4` 2,955 / 117,989。
`--max-messages` 生成的片段只用于冒烟。容器需挂载转换后的目录。

### 2.2 选择 profile

| 序列 | 配置 | 关键差异 | 检查点 RMSE |
|--|--|--|--:|
| `site3_handheld_1` | `voxel_slam_hilti.yaml` | 默认 | 2.38 cm |
| `site3_handheld_2` | `voxel_slam_hilti.yaml` | 默认 | 4.95 cm |
| `site3_handheld_3` | `voxel_slam_hilti_site3_03.yaml` | `min_imu_samples: 800`（约 2 s） | 4.28 cm |
| `site3_handheld_4` | `voxel_slam_hilti.yaml` | 默认 | 2.07 cm |
| `site1_handheld_4` | `voxel_slam_hilti_site1.yaml` | Site1 标定与稀疏 IMU | 2.06 cm |

Site3-03 用 800 个样本把检查点 RMSE 从 5.53 降到 4.28 cm；但这不能当全局默认：用到 02/04 会退到 5.04／3.77 cm；Site1 的 IMU 更稀疏，窗口会推迟到 9 s 左右并丢掉首个检查点。`min_imu_samples` 在 voxel/replay 路径生效；低于 30 时 EKF 仍按 30 个样本起步，默认 20 的行为不变。

### 2.3 回放

把匹配的配置传给 `autonomy.localization --localization_mode=argus --argus_config=...`，同时设置 `--argus_imu_topic=/imu --argus_lidar_topic=/points`。需要最终轨迹时按 §1.1 前台运行并等待正常退出。消息 TF 帧名以实际 bag 为准；不同设备或安装批次需要重新核对 LiDAR 到 IMU 的外参。

```bash
# Argus 启动后，在独立终端回放，使用实际挂载路径。
autolink recorder play -f /path/in/container/site3_handheld_1.record \
  -c /imu /points -r 1.0
```

### 2.4 评估口径

HILTI 的测量真值可能仅包含离散检查点。评估使用 IMU 到 `measurement_tip` 的标定杆臂，把估计位置转换到测量点后做一次 SE3 对齐。检查点 RMSE 与连续轨迹 ATE 分开报告；没有连续真值时，不能声明全轨迹达到 5 cm。还应检查 TXT 是否实际下载成 HTML 错误页面。

## 2.5 Livox Mid360

对应 Voxel-SLAM README §4.4：`roslaunch voxel_slam vxlm_mid360.launch` 后 `rosbag play jungle_challenge.bag --pause`。该 bag 开袋即高速，必须开 Livox IMU g 单位缩放与重力 BA。

| 模块 | 终端 | cwd | 命令 |
|------|------|-----|------|
| Argus | 1 | 仓库根 | `autolink launch start localization_argus_mid360.launch` |
| 回放 | 2 | 仓库根 | `autolink recorder play -a -r 1.0 -f data/jungle_challenge.record` |
| Autoviz | 3 | 仓库根 | `./build/bin/autoviz --config autoviz/config/argus_mid360.autoviz` |

不要 `--loop`。消息头时间戳不随循环偏移，EKF 会报 `LiDAR end time did not advance` 并卡住。

### 2.5.1 转 record

Livox `CustomMsg` 转成带逐点 `t`（UINT32，纳秒偏移）的 `PointCloud2`：

```bash
PYTHONPATH=$PWD python3 -m autonomy.tools.rosbag convert \
  data/jungle_challenge.bag -o data/jungle_challenge.record \
  --leading-slash --skip-unsupported
```

### 2.5.2 启动

当前布局下 Argus 二进制在 `build/bin`。Debian `libopencv_sfm` 会再链一条 `libglog.so.0`，与 `/usr/local/lib/libglog.so.1` 冲突。用去 `opencv_sfm` 的副本启动：

```bash
mkdir -p /tmp/argus-bin
cp -f build/bin/autonomy.localization /tmp/argus-bin/
patchelf --remove-needed libopencv_sfm.so.410 /tmp/argus-bin/autonomy.localization
export PATH=/tmp/argus-bin:/workspace/autonomy/build/bin:$PATH
export LD_LIBRARY_PATH="/workspace/autonomy/build/lib:/usr/local/lib:${LD_LIBRARY_PATH:-}"
export AUTOLINK_LAUNCH_PATH=/workspace/autonomy/autonomy/localization/launch
cd /workspace/autonomy
autolink launch start localization_argus_mid360.launch
```

日志：`ArgusNode started (voxel_slam) ... imu=/livox/imu lidar=/livox/lidar` 后再播。看到 `vxslam scale_gravity=`（Livox 加速度模长 < 2 时应为 9.81）与 `MotionInit success`。

配置对齐 `VoxelSLAM/config/mid360.yaml`：外参平移 `[-0.011, -0.02329, 0.04412]`、`down_size: 0.1`、`voxel_size: 1`、`livox_imu_scale: true`、`enable_gravity_ba: true`、`dept_err: 0.02`、`beam_err: 0.05`。

### 2.5.3 回放

```bash
autolink recorder play -a -r 1.0 -f data/jungle_challenge.record
```

`-l/--loop` 禁止。对应 Voxel-SLAM 的 `--pause`：先起 Argus，确认订阅后再播。

### 2.5.4 可视化

对齐 `VoxelSLAM/rviz_cfg/back.rviz`。Fixed Frame `camera_init`（`map` 的单位子帧）。Autoviz 空 `PointCloud2` 会清 decay 历史，等价 VoxelSLAMPointCloud2。

| 显示 | 话题 | Voxel-SLAM |
|--|--|--|
| current scan | `/map_scan` | 当前去畸变世界系扫描，红点 |
| current path | `/map_path` | `nav_msgs/Path`，蓝 |
| current map | `/map_cmap` | 当前会话关键帧 + 滑窗（`j+=3`）。Autoviz Decay 队列只有 64 条，不能叠 300 s，所以发累积快照、Decay 0 |
| previous path | `/map_true` | 历史会话路径 |
| previous map | `/map_pmap` | 历史会话地图 |
| init map | `/map_init` | MotionInit 成功时锁存 |
| Image | `/Camera_BL` | 与 `back.rviz` 相同 |

`/argus/cloud_*` 仍发布，Oxford 用的 `argus.autoviz` 不受影响。`/map_test` 预留，当前不发 ICP 调试云。

## 2.6 Livox Avia

对应 Voxel-SLAM README：`roslaunch voxel_slam vxlm_avia.launch` 后 `rosbag play compus_elevator.bag --pause`。电梯内跟踪会反复 `system_reset`，出梯后才稳住。蓝点云 `/map_init` 是当次 MotionInit 的地图；归档会话发到 `/map_pmap`。回放结束后发 `/finish`（等价 `rosparam set finish true`）做顶层 GBA，不要立刻 `launch stop`。

| 模块 | 终端 | cwd | 命令 |
|------|------|-----|------|
| Argus | 1 | 仓库根 | `autolink launch start localization_argus_avia.launch` |
| 回放 | 2 | 仓库根 | `autolink recorder play -a -r 1.0 -f data/compus_elevator.record` |
| Autoviz | 3 | 仓库根 | `./build/bin/autoviz --config autoviz/config/argus_avia.autoviz` |
| finish | 2（回放结束后） | 仓库根 | 见 §2.6.3 |

### 2.6.1 转 record

```bash
PYTHONPATH=$PWD python3 -m autonomy.tools.rosbag convert \
  data/compus_elevator.bag -o data/compus_elevator.record \
  --leading-slash --skip-unsupported
```

话题：`/livox/lidar` PointCloud2、`/livox/imu`、`/left_camera/image/compressed`。时长约 694 s。

### 2.6.2 启动

与 §2.5.2 相同的 `PATH` / `patchelf` 环境，然后：

```bash
autolink launch start localization_argus_avia.launch
```

配置对齐 `VoxelSLAM/config/avia.yaml`：外参平移 `[0.04165, 0.02326, -0.0284]`、`degrade_bound: 10`、`plane_eigen_value_thre: [4,4,4,4]`、`prev_halt: 10`、`jud_default: 0.5`、`icp_eigval: 10`、`gba_local_win/gba_merge_size: 10/5`（官方 GBA 线程写死值）、`gba_minimum_eigenvalue: 0.1`、`livox_imu_scale: true`、`G_m_s2=9.8`、EKF `cov_gyr=0.1`、LocalBA 预积分 `cov_gyr=0.01`。LIO 退化用官方 `λ_min(nnt)<14`，失败帧仍进滑窗，净失败超过 `degrade_bound` 才 `system_reset`。滑窗顺序对齐官方：insert → cut → recut → degrade → LocalBA → 把 `x_buf[0]` 入回环队列 → margi。回环在独立线程消费 LI-BA 最老帧（每 `win_size` 帧叠一关键帧）。图像话题 `/left_camera/image/compressed` 只给 Autoviz，不进估计。

多会话对齐官方 `reset_flag`：LIO 线程只 `system_reset` 滑窗，并把未消费的 `buf_lba2loop` swap 到 `buf_lba2loop_tem`；loop 线程把 tem 并入旧 `scan_poses` 后开新会话。官方 `system_reset` 用当前帧 IMU 做 `IMU_init`，**保持 `init_flag`**，重力 scale 只用第一次 `imupre_scale_gravity`（日志 `imupre_scale_gravity=`）。`MotionInit failed` 同样只清滑窗 + 该 IMU 重置，不归档。电梯内：`system_reset (degrade)` → `Session archived` → 反复 `MotionInit failed` 直到出梯。`motion_init` 与官方一致：`eigvalue[0] < 15` 即失败（不再用独立平面绕过）。成功帧对齐官方：对同一 `voxhess` 再跑一次非重力 LI-BA 后 enqueue+margi。`/map_pmap` 在归档后发历史关键帧；`/map_cmap` 当前会话累积图。reset 时清空 `world_voxels_`，不把归档会话回灌进 `/argus/cloud_map`，也不发空 `cmap`（Foxglove latest-only 会被清空）。MotionInit / `kPropagateOnly` 仍发 TF（主链 `map → odom → base_link`，`camera_init` 挂在 `map`，`imu_link`/`livox_frame` 挂在 `base_link`）和 `/map_pmap`。Foxglove 占满 SHM 时丢该次写，不抢 reader。

LIO/IMU 对齐：EKF 与预积分为官方中点 `0.5(a1+a2)*scale-ba`、噪声 `σ²dt²`、扫描末端外推；LocalBA 首帧 15-DoF 硬钉，只写回 `R/p`（`g_update==2` 才写 `g`）；Recut 只 `feat_map_slide_`。回环 `loop_update` 先拷 `buf_lba2loop` 再拿 `map_mutex_`（避免死锁），`mp[i]=i` 后切 buf 与最近 5 关键帧；PGO 用插入时 `odom_R/p`。BTC 地面默认；GBA 子图下采样 `voxel_size/8`；`/finish` 一次 HBA 且图无回环边。同步：IMU>4 且 `imu_last>pcl_end`，`curvature>0.11` 的点在求结束时刻前丢弃；下采样负坐标 `loc-=1`，点数 `<500` 则 `down_size/2` 重试。

### 2.6.3 回放与 finish

```bash
autolink recorder play -a -r 1.0 -f data/compus_elevator.record
```

`-l/--loop` 禁止。播完后**进程保持运行**，发布 `/finish`：

```bash
PYTHONPATH=$PWD python3 - <<'PY'
import time
import autolink
from automsgs.msgs.std_msgs.bool_pb2 import Bool
autolink.init("argus_finish")
node = autolink.Node("argus_finish")
writer = node.create_writer("/finish", Bool)
msg = Bool(); msg.data = True
for _ in range(5):
    writer.write(msg)
    time.sleep(0.2)
autolink.shutdown()
PY
```

等日志 `GBA finish`。Autoviz 仍订阅 `/map_*`；此时地图应对齐。`autolink launch stop` 会截断 GBA，只在收尾完成后再停。

### 2.6.4 可视化

与 §2.5.4 相同的 `back.rviz` 布局，Fixed Frame `camera_init`。对齐 [官方视频 ~2:00](https://youtu.be/Cg9W01aIUzE?t=120)（`private2` / `compus_elevator`）：

1. 第一段行走：`/map_cmap` 白点累积（`down_size` 0.1 m 叶），红 `/map_scan`，蓝 `/map_init` 与 `/map_path`。
2. 进电梯：`Odometry system_reset (degrade)` + `Session archived`，第一段进 `/map_pmap`（Intensity 按会话着色），`/map_cmap` 清空一次。
3. 出电梯：再次 `MotionInit success`，蓝 `/map_init` 是新会话局部图。
4. 回到起点：日志 `Loop cross-session` + `Online ISAM2 dx.p.norm`，第二段图对齐到第一段（`/map_pmap` 与 `/map_cmap` 会按新位姿重发）。
5. 播完发 `/finish`，等 `GBA finish` 做顶层 BA（视频末尾整图对齐）。

不要 `-l` 回放。Autoviz：`autoviz/config/argus_avia.autoviz`。

TF 主链：`map → odom → base_link`。`--argus_map_frame=camera_init` 时 `camera_init` 以单位变换挂在 `map` 下（点云仍用该帧）；`imu_link` / `livox_frame` 挂在 `base_link`。空名 `""` 与 `laser` / `camera` 不应再作为并行根。

## 3. 跑 AutoSim 仿真

TurtleBot3 Habitat：`/imu`（`imu_link`）+ `/points`（`laser_link`）。`localization_argus_autosim.launch` **只起 Argus**，不拉仿真。

| 模块 | 终端 | cwd | 命令 |
|------|------|-----|------|
| AutoSim | 1 | 仓库根 | `BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy src/autonomy/autosim/scripts/run.py sim` |
| Argus | 2 | 源码包根 | `autolink launch start localization_argus_autosim.launch` |
| Autoviz | 3 | 仓库根 | `./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz` |
| 遥控（可选） | 4 | 仓库根 | `BACKEND=habitat MODE=slam src/autonomy/autosim/scripts/teleop.py` |

不要在仓库根执行 `autosim/scripts/run.py`：脚本在 `src/autonomy/autosim/scripts/run.py`。

### 3.1 启动

```bash
cd /workspace/autonomy
BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy \
  src/autonomy/autosim/scripts/run.py
```

场景是室内 MP3D `17DRP5sb8fy`，spawn `[-4.0, 0.18, 0.0]`。等 Habitat 窗口起来、SHM 写出 `/imu` 和 `/points` 再起 Argus。

```bash
cd /workspace/autonomy/src/autonomy
autolink launch start localization_argus_autosim.launch
```

Argus 侧使用 `--argus_config=autonomy/localization/argus/config/voxel_slam_autosim.yaml --argus_lidar_frame=laser_link`。日志顺序：`Odometry initialized` → 一次 `vxslam scale_gravity=... init_num=` → `MotionInit success`。之后 Voxel-SLAM 默认不再每帧打 INFO。

Autoviz 的 Fixed Frame 仍是 `map`，室内把网格/视距收到十几米。`/points` 在 `laser_link`，不要按 Oxford 的 `lidar_link` 去找；显示表见 §1.5。

### 3.2 停止

先停 Argus，再在仿真终端 Ctrl-C：

```bash
autolink launch stop localization_argus_autosim.launch
```

### 3.3 输出

输入 `/imu`、`/points`（可选 `/camera/rgb/image_raw`，当前不估计）。输出 `/argus/odometry`、`/argus/trajectory`、`/argus/cloud_map`、`/argus/cloud_registered`、`/tf`（主链 `map → odom → base_link`，传感器与 `camera_init` 挂在其上）。

完整轨迹写到配置 `trajectory_path` 指定的现有输出目录，用绝对路径。`/argus/trajectory` 的显示缓冲有长度上限，订阅捕获也可能丢消息，二者都不能替代完整轨迹文件。

## 4. 配置

### 4.1 `pipeline: voxel_slam` 的键适用范围

replay 驱动与 `ArgusNode` 的 voxel 后端行为一致：

- **生效**：`voxel/*` 全部；`initialization/min_imu_samples` 与 `initialization/gravity_magnitude` 会映射进 voxel 配置。
- **不生效**：`initialization/max_accel_variance`、`local_mapping/window_size`。这两项只服务 app 层 `Initializer`/`LocalMapping`；voxel 路径的窗口由 `voxel/win_size` 决定，加速度方差门槛没有被读取。
- `trajectory_path`、`pipeline`、`components/*` 由运行时或构建器使用。

### 4.2 关键参数对照

| 键 | Oxford | HILTI | Mid360 | Avia | AutoSim | 说明 |
|--|--:|--:|--:|--:|--:|--|
| `voxel/down_size` | 0.5 | 0.25 | 0.1 | 0.1 | 0.08 | 体素下采样；室内需更细 |
| `voxel/voxel_size` | 1.0 | 1.0 | 1.0 | 1.0 | 0.2 | 地图体素 |
| `voxel/win_size` | 10 | 10 | 10 | 10 | 10 | 滑窗帧数 |
| `voxel/points_have_timestamps` | true | true | true | true | false | 仿真扫描已运动补偿 |
| `voxel/livox_imu_scale` | false | false | true | true | false | Livox IMU 以 g 为单位 |
| `voxel/enable_loop` | true | true | true | true | false | 回环 |
| `voxel/enable_gba` | true | true | true | true | false | 全局 BA |
| `voxel/enable_local_ba` | true | true | true | true | false | 局部 BA |
| `voxel/enable_gravity_ba` | true | false | true | false | false | 周期重力精化；Mid360 开袋高速需要 |
| `voxel/gba_maximum_iteration_count` | 6 | 3 | 6 | 6 | 1 | 收尾体素重建次数 |
| `initialization/min_imu_samples` | 20 | 20（Site3-03 为 800） | 30 | 20 | 20 | 初始化所需 IMU 样本 |

### 4.3 收尾：顶层 GBA 与重力精化

顶层 GBA 轮数按序列长度自适应，代码在 `voxel_slam.cpp`：

```cpp
const int gba_passes = static_cast<int>(scan_poses_.size()) >= 4500 ? 4 : 2;
```

没有对应配置项。短序列两轮，长序列四轮：第一轮 PGO 后当前会话子图按修正后的扫描位姿刷新，后续轮次在优化后的几何上重新线性化，而不是重复同一批边。实测长序列受益（Keble 04 两轮 12.32 cm、四轮 11.45 cm），短序列多跑会变差（同组对照 Blenheim 02 两轮 3.02 cm、三轮 8.4 cm）。需要临时对照时改这里并重编。

`voxel/enable_gravity_ba` 默认关闭，Oxford profile 打开（配合 `gba_maximum_iteration_count: 6`）。开启后，只有满窗的几何约束和姿态变化都足以区分重力方向与加速度计零偏时，才按窗口周期更新重力方向；更新保留配置的重力模长，并使用入窗速度及零偏先验。评估时分别记录跟踪重置、轨迹连续性和精度；少重置或收尾成功不能替代带官方真值的 ATE 验收。

Oxford 配置用 `calibration/imu.yaml` 随机游走密度的平方作为陀螺仪和加速度计零偏的每秒方差；换数据集时这两项要跟着标定走。

收尾让离线时间明显增加，在线轨迹不变：两轮基线下 Keble 02 与两条 Observatory 序列约 16–19 秒，长序列超过一分钟；四轮会继续拉长。不要为验收按固定延时停止进程，检查最终轨迹前应等进程正常退出。

### 4.4 内存与归档

归档的关键帧和分层子图把现有下采样结果直接写入空容器，避免长期保留采样前的容量。Oxford Keble 02 与 HILTI `site3_handheld_2` 的 x86 对照均验证了归档点字段等价和在线轨迹一致；这是内存优化，不改变采样密度。落盘函数在文件关闭后检查写入状态，设备满时不得把未完成的轨迹或地图报告为保存成功。

## 5. 输出与验收

### 5.1 话题与 TF

| 方向 | 话题 | 说明 |
|--|--|--|
| 入 | `/imu`、`/points` | 必须；`/camera/rgb/image_raw` 当前不参与估计 |
| 出 | `/argus/odometry` | 当前位姿 |
| 出 | `/argus/trajectory` | 估计轨迹（显示缓冲有上限） |
| 出 | `/map_path` | 当前会话 `nav_msgs/Path` |
| 出 | `/argus/cloud_map` | 世界系全局点云 |
| 出 | `/argus/cloud_registered` | 当前帧（已变到 map） |
| 出 | `/tf` | `map → odom → base_link`；`camera_init` 挂 `map`，`imu_link`/`livox_frame` 挂 `base_link` |

### 5.2 三种轨迹口径

验收时区分三类位姿，报告里写明用的是哪一种：

| 口径 | 来源 | 用途 |
|--|--|--|
| 因果（causal） | 逐帧实时发布的里程计 | 在线精度、实时性 |
| 归档（archived） | 滑窗后续帧重估后的关键帧位姿 | 离线分析 |
| 最终（final） | 正常停止后的全局优化轨迹 | 最终 ATE |

单文件即使在停止前导出，也可能叠加当前归档中的修正；检查在线精度应保存节点实时发布的里程计并单独评分。最终 ATE 达标不能替代在线验收。

### 5.3 输入完整性

传感器读取使用 FIFO。命令行支持 `--argus_imu_queue_depth` 与 `--argus_cloud_queue_depth`，取值范围 1–4096，默认 2048 / 32。较大的有界缓冲可用于完整 record 回放，但不能代替计算吞吐验证。结束回放后要等待已入队数据处理完，再正常停止节点；核对日志中的 `imu_received`、`clouds_received` 与转换工具给出的计数，并检查初始化、重置和轨迹时间覆盖。

运行时，扫描等待最后一个 IMU 样本。如果 IMU 先完成同步，节点会唤醒扫描处理，不再等待下一帧点云。有点时间的相邻扫描重叠时，去畸变会使用以前一帧校正后位姿为锚点的历史 IMU 区间补偿重叠部分；预积分仍从上一帧结束时刻开始，不重复累计。传播、预积分和初始化去畸变以各自端点姿态投影比力；前端如果启用了以 g 为单位的 IMU 兼容模式，交给预积分和初始化的已同步数据包统一以 m/s² 表示，原始传感器消息和下一帧同步所用的尾部样本保留原单位。

核对 `odometry_published`、`odometry_write_failures`、`trajectory_poses` 和实际订阅数量。`imu_drained_poses` 是由 IMU 唤醒后处理的位姿数。端到端延迟从点云及覆盖扫描尾部的 IMU 均已发布时计起，并记录启动阶段的例外。

### 5.4 参考系与对齐

Oxford 的官方 GT 位姿定义在 base frame，Argus 估计状态定义在 IMU frame。评估前用官方 `configs/sensor.yaml` 的固定标定转换：

```text
T_imu_lidar = inverse(T_cam_imu) * T_cam_lidar
T_imu_base = T_imu_lidar * inverse(T_base_lidar)
T_world_base = T_world_imu * T_imu_base
```

官方 `T_base_lidar` 的平移为 `[0,0,0.124]`，四元数 xyzw 为 `[0,0,1,0]`。GT 来自 LiDAR 点云向独立 TLS 地图的配准，不能将估计参考轨迹冒充为 GT。固定标定转换后做一次 SE3 对齐；不拟合尺度、外参或时间偏移。

时间关联阈值必须写入报告；严格 0.01 s 与诊断 0.05 s 的结果应分别标明。

### 5.5 退出码与日志判据

如果全局优化没有产生有效的位姿图，回放应返回失败，原生节点不会写入最终轨迹。使用 `autonomy.localization --localization_mode=argus` 时，最终优化失败、要求输出但未完成初始化，或保存会话和轨迹失败，都会让进程退出码非零。验收同时检查退出码、`GBA finish` 和新创建的轨迹文件。

启用 GTSAM 时，如果收尾的 Cholesky 分解报告数值不定，Argus 会保留原约束和各轴方差，用 QR 重试同一张图。收尾成功不代表跟踪正常；仍需检查运动初始化后有无重置、连续位姿是否出现跳变，并记录有效点云更新与仅 IMU 传播位姿的范围。

完整回环与全局优化验证需要构建时找到 GTSAM，并确认编译定义 `ARGUS_HAS_GTSAM=1`；仅配置 `enable_loop` 不证明对应求解路径已执行。使用独立安装目录时，运行环境还需包含 GTSAM 及其依赖库所在目录。

### 5.6 地图发布与实时性

全量地图 `/argus/cloud_map` 的序列化和发送由后台线程完成。待发送队列只保留最新完整快照；拥塞时允许替换待发地图，里程计仍逐帧同步发布。停机日志中的 `Argus map publisher summary` 记录发送、替换和失败次数。实时性验收应保留实际地图订阅，核对位姿数量和地图内容，并单列稳态 p99 与超过 100 ms 的样本。

HILTI 场景仍以配置的 `voxel/down_size` 初始化。起始窗口几何可用、但独立平面较少时，跟踪阶段会选择更细的体素采样，重置时恢复配置值并重新判断。可从 `MotionInit selected tracking leaf` 日志核对实际尺寸；细采样会增加点数和内存。

收尾的空间回访先尝试常规朝向范围。没有通过几何校验的候选时，才尝试近距离大转角子图；仍要求双向配准一致、足够的平面方向约束，并提高重叠要求。它不会改写已经发布的在线轨迹，不能替代实时跟踪与失稳恢复。

## 6. 故障排查

| 现象 | 原因 | 处理 |
|--|--|--|
| `free(): invalid size` | `LD_LIBRARY_PATH` 里 install 在前 | 把 `build/autonomy/lib` 放到最前 |
| `Cannot find launch file` | 不在源码包根，且未设 launch 路径 | `cd` 到源码包根或设 `AUTOLINK_LAUNCH_PATH` |
| `basic_string::_M_construct null` | 库与驱动头文件不一致（`OdometryConfig` 布局变化） | 用同一份头文件重编库和驱动 |
| 收尾被截断、没有 `GBA finish` | `autolink launch stop` 期限约 3 秒 | 用 §1.1 的前台命令，等正常退出 |
| 退出码非零、无最终轨迹 | 初始化未完成、GBA 失败或写盘失败 | 查日志中的初始化、`GBA finish` 与写盘错误 |
| 轨迹只有几十个点 | 用了 `/argus/trajectory` 的订阅缓存 | 用 `trajectory_path` 落盘的完整文件 |
| 点云无时间戳导致去畸变异常 | 数据缺逐点时间 | 设 `voxel/points_have_timestamps: false` |
| `flag logtostderr defined more than once` | `libopencv_sfm` 再链 `libglog.so.0` | `patchelf --remove-needed libopencv_sfm.so.410` 后用副本启动 |
| `LiDAR end time did not advance` | record `--loop` 后消息头时间回绕 | 停 launch 再 start，回放不要 `-l` |
| `msg_size … exceeds SHM hard cap` | `/map_pmap` 大于 `AUTOLINK_SHM_MAX_MSG_SIZE`（默认 256 MiB） | `export AUTOLINK_SHM_MAX_MSG_SIZE=512M` 后重启 launch |
| `acquire block failed` / `all blocks busy` | Foxglove 握着 >16 MiB 地图云的 SHM 块 | 已 latest-only + 点云封顶 20 万；重启 launch 加载新 `.so`。Foxglove 只订 `/map_cmap`，不要同时订 `/argus/cloud_map` |
| TF 树多一个 `""` 根 | 空 / 引号 frame_id 进了 `/tf` 或 Autoviz 缓冲 | 重启 Autoviz；Argus 与 TF 面板已丢弃空名 |
| `MotionInit failed` 每秒刷屏 | 电梯内几何退化，初始化窗口不够平面 | 预期；出梯后应出现 `MotionInit success`。失败不归档；只有 `degrade_cnt > degrade_bound` 才 `system_reset (degrade)` + `Session archived` |
| 电梯后无 `/map_pmap`、无跨会话回环 | LIO 未净失败超界，或 loop 未消费 `reset_flag` | 心跳应见 `degrade=` 上涨；成功路径：`system_reset (degrade)` → `Session archived` → `Loop cross-session` |
| `Too Less Voxel` | 局部 BA 体素少于线程数（电梯/窄走廊） | Voxel-SLAM 同样有；已改为每 50 次打一条 INFO |
| 仿真轨迹呈“串珠” | 体素太少、IMU 滑行 | 检查 `down_size`/`voxel_size`，室内先关 loop 与 GBA |
| Autoviz 启动失败 | 系统 Qt 低于 6.4，未编译 | 用 `build/autonomy/bin/autoviz` 或升级 Qt |
| HILTI 真值文件像网页 | 下载得到 HTML 错误页 | 重新下载并核对文件头与 SHA |

## 7. 当前精度与限制

以下数字是 2026-12-02/03 在固定外参、无尺度/时间拟合条件下的实测基线，用于回归对照，不是对新场景的保证。Oxford 汇总使用统一两轮收尾；当前代码对 ≥4500 帧序列自动四轮，长序列结果会与表中不同（Keble 04 四轮 11.45 cm）。

| 数据集 | 口径 | 结果 |
|--|--|--|
| HILTI Site3-01/02/03/04、Site1-04 | 检查点 RMSE | 2.38 / 4.95 / 4.28 / 2.07 / 2.06 cm，全部 ≤5 cm |
| Oxford 13 段 | 最终 ATE（50 ms） | 7/13 ≤5 cm；最好 Christ Church 03 1.45 cm，最差 Bodleian 02 54.30 cm |
| Oxford 13 段 | 在线 ATE | 最接近门槛 Keble 03 5.02 cm |
| AutoSim Habitat | 最终 / 在线 ATE | 1.89 mm / 9.30 mm |
| Oxford Keble 02 回放 | 单进程服务时延 | p50 24.8 / p95 34.6 / p99 42.5 ms |
| HILTI Site3-03 回放 | 单进程服务时延 | p50 9.3 / p95 22.7 / p99 27.2 ms |

两轮收尾加周期重力精化相对单轮的改善：Blenheim 01/02 由灾难性发散恢复到 12.42／3.28 cm，Keble 04 18.20→12.32，Christ Church 05 31.80→12.65，Bodleian 02 87.77→54.30；代价是 Christ Church 02 5.60→5.89、Blenheim 05 3.81→5.00（压线）。

已知限制：

- Oxford 仍有 6 段最终 ATE 超过 5 cm，集中在长序列与弱几何场景；在线精度尚未全面达标。
- HILTI 只有离散检查点，不能据此声明连续轨迹精度。
- 图像不参与估计；需要视觉约束时不属于当前 voxel 后端。
- 时延数字来自单进程离线回放，不等于端到端上线预算。
