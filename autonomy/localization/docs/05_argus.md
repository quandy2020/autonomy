# 5. Argus 激光–惯性 Voxel-SLAM

Autolink 节点 `ArgusNode` 把 `/imu`、`/points` 交给 Voxel-SLAM。这里使用纯 LIO，图像不参与估计。

**每个模块单独起**，不要写进同一条 launch。两条 Argus launch 不要同时开。KITTI 双目不要接 Argus。环境见 [02_setup.md](02_setup.md)；下载见 [03_datasets.md](03_datasets.md)。库与离线 replay：[Argus README](../argus/README.md)、[Voxel-SLAM](../argus/docs/13_voxel_slam.md)。

| | 数据集（Oxford Spires） | AutoSim 仿真 |
|--|--|--|
| 数据 | record / raw 发布器 | Habitat `BACKEND=habitat MODE=slam` |
| Argus | `autonomy.localization` 前台运行（见 §1.1） | `localization_argus_autosim.launch`（**只起定位**） |
| Voxel-SLAM | `config/datasets/voxel_slam_oxford.yaml` | `voxel_slam_autosim.yaml` |
| `/points` 坐标系 | `lidar_link` | `laser_link` |
| cwd（数据 / Autoviz） | 仓库根 `/workspace/autonomy` | 同左 |
| cwd（Argus launch） | 源码包根 `/workspace/autonomy/src/autonomy` | 同左 |

路径约定：

- **仓库根** `/workspace/autonomy`：AutoSim、`run.sh`、`autoviz`、相对 `src/autonomy/...` 的配置。
- **源码包根** `/workspace/autonomy/src/autonomy`：`autolink launch start xxx.launch`。在仓库根直接 start 会 `Cannot find launch file`，除非设了下面的 `AUTOLINK_LAUNCH_PATH`。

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

留在仓库根起 launch 时：

```bash
export AUTOLINK_LAUNCH_PATH=/workspace/autonomy/src/autonomy/autonomy/localization/launch
```

---

## 1. 跑数据集

Oxford Spires：IMU + 3D 激光。优先播已转换的 sibling `.record`（`/points`、`/imu`、`/gt` PoseStamped）。容器 `/data` 须挂到宿主机 Oxford 根（`.../datasets/Oxford/sequences/`）；若 `/data` 不是这块盘，用仓库副本（相对仓库根）`src/autonomy/data/records/oxford/`。

| 模块 | 终端 | cwd | 命令 |
|------|------|-----|------|
| Argus | 1 | 独立输出目录 | `autonomy.localization`（见 §1.1） |
| 回放 | 2 | 见命令 | `autolink recorder play` 或 `python3 -m autonomy.tools.datasets publish` |
| Autoviz | 3 | 仓库根 | `./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz` |

### 1.1 Argus

按前文设置库路径，在独立输出目录中前台启动定位。看到 `ArgusNode started` 后再播：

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

回放结束并排空队列后，在定位终端按一次 Ctrl-C。等 `GBA finish`、写入 `trajectory.tum`
并返回 shell，再评估最终轨迹。`autolink launch stop` 的强制停止期限为 3 秒，
会截断约 16–19 秒的 Oxford 收尾；前台命令用于需要最终轨迹的验收。

Oxford 配置默认开启 `voxel/enable_gravity_ba`（周期重力精化，配合
`gba_maximum_iteration_count: 6` 与两轮顶层 GBA 收尾）。13 段实测：**7 段最终
≤5 cm**，Blenheim 01/02 从灾难性发散恢复到 **12.42／3.28 cm**，Keble 04 18.20→12.32、
Christ Church 05 31.80→12.65 cm。两轮收尾让离线时间约翻倍，在线轨迹不变。需要对比
时，把 `enable_gravity_ba` 改回 false；单轮收尾可把 `kGbaPasses` 改回 1。

`pipeline: voxel_slam` 的配置键适用范围（replay 驱动与 ArgusNode 的 voxel 后端一致）：

- 生效：`voxel/*` 全部；`initialization/min_imu_samples` 与 `initialization/gravity_magnitude` 会映射进 voxel 配置。
- 不生效：`initialization/max_accel_variance`、`local_mapping/window_size`。这两项只服务 app 层 `Initializer`/`LocalMapping`；voxel 路径的窗口由 `voxel/win_size` 决定，加速度方差门槛没有被读取。
- `trajectory_path`、`pipeline`、`components/*` 由运行时或构建器使用。

### 1.2 回放

```bash
# /data 已挂 Oxford：
autolink recorder play -a -r 1.0 -f \
  /data/Oxford/sequences/2024-03-12-keble-college-02/2024-03-12-keble-college-02.record

# 否则（仓库根）：
cd /workspace/autonomy
autolink recorder play -a -r 1.0 -f \
  src/autonomy/data/records/oxford/2024-03-12-keble-college-02.record
```

没有 record 时从 raw 发布（`--no-image` 与当前 LIO 一致）：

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

冒烟：raw 用 `--max-frames 400`；record 用 `-r 2.0`。`--rate 1.0` 为数据集实时；keble-02 约三千帧 / 5 min。不要 `--loop`。开始下一次验收前先停止上一轮播放器，等待定位正常退出，再使用新目录启动定位。

raw 发布默认 `/gt/odometry` 与 `/gt/path`（`--no-gt` 可关）。record 真值是 `/gt`。真值使用 `processed/trajectory/gt-tum.txt`。`vilens-slam-tum.txt`、`hba-tum.txt` 及其副本属于估计参考轨迹，不能作为 `/gt` 或精度验收真值。旧 record 的 `/gt` 若来自这些文件，需要重新转换后再评估。

需要重新生成 Oxford record 时，在源码包根执行，输出到已存在的独立目录：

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

对照 `raw/lidar-clouds` 和 `raw/imu.csv` 的输入数，检查 record 的 `/points`、
`/imu` 与 `complete: True`。输入截断或写入失败时，不发布本次新 record；已有
转换结果仍保留。序列无 `processed/trajectory/gt-tum.txt` 时，只验证回放完整性。

### 1.3 Autoviz

```bash
cd /workspace/autonomy
./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz
```

若提示没有该文件，多半是系统 Qt 低于 6.4 跳过了编译；二进制应在 `build/autonomy/bin/autoviz`。Fixed Frame 用 `map`。校园尺度把视距拉大；原始 `/points` 会盖住地图，核轨迹时关掉 LidarScan。开头若干帧做 IMU / MotionInit。

| 显示 | 话题 | 含义 |
|------|------|------|
| ArgusCloudMap | `/argus/cloud_map` | 世界系全局点云 |
| ArgusCloudRegistered | `/argus/cloud_registered` | 当前帧（已变到 map） |
| ArgusTrajectory | `/argus/trajectory` | 估计轨迹 |
| GroundTruthPose | `/gt` | record 真值 |
| GroundTruthPath | `/gt/path` | raw 发布器真值 |
| ArgusOdometry | `/argus/odometry` | 当前位姿 |
| LidarScan | `/points` | 原始雷达（Oxford：`lidar_link`；AutoSim：`laser_link`） |

ATE：估计从原点起步，GT 在测绘系，必须做 SE3 对齐后再报 RMSE。历史约 10 cm 的结果不能代替当前代码验收；须记录真值路径、数据覆盖范围、是否发生重置，以及实际 ATE RMSE。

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

估计与真值的坐标系不一致时（例如 HILTI 的 IMU 与测量尖端），先按标定把估计换到真值坐标系再对齐；`evaluate_hilti_survey.py` 用的是同一套逻辑。

### 1.4 离线文本 replay（不经 Autolink）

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

### 1.5 HILTI：bag 转 record 与回放

HILTI 的原始话题为 `/hesai/pandar` 与 `/alphasense/imu`，使用同一套
`autonomy.tools.rosbag` 工具及 `hilti` 预设转成 `/points`、`/imu`。
转换在宿主机执行，估计与 record 回放使用 Autolink，不依赖 ROS 节点。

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

`info` 必须显示 `complete: True`。四条实录的点云 / IMU 计数分别为：
`site3_handheld_1` 972 / 38,811，`site3_handheld_2` 1,482 / 58,940，
`site3_handheld_4` 1,069 / 42,691，`site1_handheld_4` 2,955 / 117,989。
`--max-messages` 生成的片段只用于冒烟。容器需挂载转换后的目录。

Site3 的 `site3_handheld_1/2/4` 使用 `argus/config/datasets/voxel_slam_hilti.yaml`，Site1 的
`site1_handheld_4` 使用 `argus/config/datasets/voxel_slam_hilti_site1.yaml`。
`site3_handheld_3` 用 `voxel_slam_hilti_site3_03.yaml`：同一台设备，只把
`initialization/min_imu_samples` 提到 800（约 2 s），检查点 RMSE 5.53→4.28 cm。
800 用到 02/04 会退到 5.04／3.77 cm，Site1 的 IMU 更稀疏，窗口会推迟到 9 s 左右、
丢掉首个检查点，所以不要当作全局默认。`min_imu_samples` 现在在 voxel/replay
路径生效；低于 30 时 EKF 仍按 30 个样本起步，默认 20 的行为不变。
将匹配的配置传给 `autonomy.localization --localization_mode=argus --argus_config=...`，
需要最终轨迹时按 §1.1 前台运行并等待正常退出；同时设置 `--argus_imu_topic=/imu --argus_lidar_topic=/points`。消息 TF 帧名以实际
bag 为准；不同设备或安装批次需要重新核对 LiDAR 到 IMU 的外参。

```bash
# Argus 启动后，在独立终端回放，使用实际挂载路径。
autolink recorder play -f /path/in/container/site3_handheld_1.record \
  -c /imu /points -r 1.0
```

HILTI 的测量真值可能仅包含离散检查点。评估应使用 IMU 到
`measurement_tip` 的标定杆臂，将估计位置转换到测量点后进行一次 SE3 对齐。
检查点 RMSE 与连续轨迹 ATE 分开报告；没有连续真值时，不能声明全轨迹
达到 5 cm。还应检查 TXT 是否实际下载成 HTML 错误页面。

---

## 2. 跑 AutoSim 仿真

TurtleBot3 Habitat：`/imu`（`imu_link`）+ `/points`（`laser_link`）。`localization_argus_autosim.launch` **只起 Argus**，不拉仿真。

| 模块 | 终端 | cwd | 命令 |
|------|------|-----|------|
| AutoSim | 1 | 仓库根 | `BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy \
  src/autonomy/autosim/scripts/run.py sim` |
| Argus | 2 | 源码包根 | `autolink launch start localization_argus_autosim.launch` |
| Autoviz | 3 | 仓库根 | `./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz` |
| 遥控（可选） | 4 | 仓库根 | `BACKEND=habitat MODE=slam src/autonomy/autosim/scripts/teleop.py` |

不要在仓库根执行 `autosim/scripts/run.py`：脚本在 `src/autonomy/autosim/scripts/run.py`。

### 2.1 AutoSim

```bash
cd /workspace/autonomy
BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy \
  src/autonomy/autosim/scripts/run.py
```

场景是室内 MP3D `17DRP5sb8fy`，spawn `[-4.0, 0.18, 0.0]`。等 Habitat 窗口起来、SHM 写出 `/imu` 和 `/points` 再起 Argus。

### 2.2 Argus

```bash
cd /workspace/autonomy/src/autonomy
autolink launch start localization_argus_autosim.launch
```

`--argus_config=.../voxel_slam_autosim.yaml --argus_lidar_frame=laser_link`。日志顺序：`Odometry initialized` → 一次 `vxslam scale_gravity=... init_num=` → `MotionInit success`。之后 Voxel-SLAM 默认不再每帧打 INFO。

### 2.3 Autoviz

```bash
cd /workspace/autonomy
./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz
```

Fixed Frame 仍是 `map`。室内把网格/视距收到十几米。`/points` 在 `laser_link`，不要按 Oxford 的 `lidar_link` 去找。显示表见 [§1.3](#13-autoviz)。

### 2.4 遥控（可选）

```bash
cd /workspace/autonomy
BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy \
  src/autonomy/autosim/scripts/teleop.py
```

### 2.5 停止

先停 Argus，再在仿真终端 Ctrl-C：

```bash
autolink launch stop localization_argus_autosim.launch
```

输入 `/imu`、`/points`（可选 `/camera/rgb/image_raw`，当前不估计）。输出 `/argus/odometry`、`/argus/trajectory`、`/argus/cloud_map`、`/argus/cloud_registered`、`/tf`（`map → odom`、`map → imu_link`、`imu_link → laser_link`）。

完整轨迹应写到配置 `trajectory_path` 指定的现有输出目录，使用绝对路径。
正常关闭 Argus 后再评估该文件；`/argus/trajectory` 的显示缓冲有长度上限，
订阅捕获也可能丢消息，二者都不能直接替代完整轨迹。报告记录传感器参考系、
时间关联阈值、全序列输入计数、初始化/重置次数以及 SE3 对齐方式；禁止尺度
拟合、为降低误差选择片段或调整时间偏移。


## 3. 完整输入与参考系验收

Argus 的传感器读取使用 FIFO。命令行支持 `--argus_imu_queue_depth` 与
`--argus_cloud_queue_depth`，取值范围为 1–4096。较大的有界缓冲可用于完整
record 回放，但不能代替计算吞吐验证。结束回放后要等待已入队数据处理完，
再正常停止节点；核对日志中的 `imu_received`、`clouds_received` 与转换工具
给出的计数，并检查初始化、重置和轨迹时间覆盖。

Oxford 的官方 GT 位姿定义在 base frame，Argus 估计状态定义在 IMU frame。
评估前使用官方 `configs/sensor.yaml` 中的固定标定进行转换：

```text
T_imu_lidar = inverse(T_cam_imu) * T_cam_lidar
T_imu_base = T_imu_lidar * inverse(T_base_lidar)
T_world_base = T_world_imu * T_imu_base
```

官方 `T_base_lidar` 的平移为 `[0,0,0.124]`，四元数 xyzw 为 `[0,0,1,0]`。
GT 来自 LiDAR 点云向独立 TLS 地图的配准，不能将估计参考轨迹冒充为 GT。
固定标定转换后进行一次 SE3 对齐；不拟合尺度、外参或时间偏移。
时间关联阈值必须写入报告；严格 0.01 s 与诊断 0.05 s 的结果应分别标明。

运行时，扫描等待最后一个 IMU 样本。如果 IMU 先完成同步，节点会唤醒扫描处理，
不再等待下一帧点云。有点时间的相邻扫描重叠时，去畸变会使用以前一帧校正后位姿
为锚点的历史 IMU 区间补偿重叠部分。预积分仍从上一帧结束时刻开始，不重复累计。
传播、预积分和初始化去畸变以各自端点姿态投影比力；前端如果启用了以 g 为单位的
IMU 兼容模式，交给预积分和初始化的已同步数据包统一以 m/s² 表示，原始传感器消息
和下一帧同步所用的尾部样本保留原单位。
核对 `odometry_published`、`odometry_write_failures`、
`trajectory_poses` 和实际订阅数量。`imu_drained_poses` 是由 IMU 唤醒后处理的位姿数。
端到端延迟应从点云及覆盖扫描尾部的 IMU 均已发布时计起，记录启动阶段的例外。

全量地图 `/argus/cloud_map` 的序列化和发送由后台线程完成。待发送队列只保留
最新完整快照；拥塞时允许替换待发地图，里程计仍逐帧同步发布。停机日志中的
`Argus map publisher summary` 记录发送、替换和失败次数。实时性验收应保留
实际地图订阅，核对位姿数量和地图内容，并单列稳态 p99 与超过 100 ms 的样本。

HILTI 场景仍以配置的 `voxel/down_size` 初始化。起始窗口几何可用、但独立平面
较少时，跟踪阶段会选择更细的体素采样，重置时恢复配置值并重新判断。可从
`MotionInit selected tracking leaf` 日志核对实际尺寸；细采样会增加点数和内存。

`voxel/enable_gravity_ba` 默认关闭。开启后，只有满窗的几何约束和姿态变化都足以
区分重力方向与加速度计零偏时，才按窗口周期更新重力方向。更新保留配置的重力
模长，并使用入窗速度及零偏先验。评估时分别记录跟踪重置、轨迹连续性和精度；
少重置或收尾成功不能替代带官方真值的 ATE 验收。

如果全局优化没有产生有效的位姿图，回放应返回失败，原生节点不会写入最终轨迹。
使用 `autonomy.localization --localization_mode=argus` 时，最终优化失败、要求
输出但未完成初始化，或保存会话和轨迹失败，均会让进程退出码非零。验收同时
检查退出码、`GBA finish` 和新创建的轨迹文件。启用 GTSAM 时，如果收尾的
Cholesky 分解报告数值不定，Argus 会保留原约束和各轴方差，用 QR 重试同一张图。
收尾成功不代表跟踪正常；仍需检查运动初始化后有无重置、连续位姿是否出现跳变，
并记录有效点云更新与仅 IMU 传播位姿的范围。实时订阅用于评估在线输出。

验收时区分逐帧发布的因果位姿、使用滑窗后续帧重估的归档位姿，以及正常停止后
的全局优化位姿。单文件即使在停止前导出，也可能叠加当前归档中的修正；检查
在线精度应保存节点实时发布的里程计并单独评分。最终 ATE 达标不能替代在线验收。

归档的关键帧和分层子图将现有下采样的结果直接写入空容器，避免长期保留采样前
的容量。Oxford Keble 02 与 HILTI `site3_handheld_2` 的 x86 对照均验证了归档
点字段等价和在线轨迹一致；这是内存优化，不改变采样密度。落盘函数在文件
关闭后检查写入状态，设备满时不得把未完成的轨迹或地图报告为保存成功。

Oxford 的数据集配置使用 `calibration/imu.yaml` 随机游走密度的平方作为
陀螺仪和加速度计零偏的每秒方差。Oxford 和 HILTI 配置在正常收尾时允许三次
全局 BA 体素重建，逐帧在线位姿不变。x86 基线的 Keble 02 和两条 Observatory
序列的收尾耗时约 16–19 秒，较长的 Keble 04 超过一分钟。不要为验收按固定延时
停止进程；检查最终轨迹前应等进程正常退出。

收尾的空间回访先尝试常规朝向范围。没有通过几何校验的候选时，才尝试近距离
大转角子图；仍要求双向配准一致、足够的平面方向约束，并提高重叠要求。它不会
改写已经发布的在线轨迹，不能替代实时跟踪与失稳恢复。

完整回环与全局优化验证需要构建时找到 GTSAM，并确认编译定义
`ARGUS_HAS_GTSAM=1`；仅配置 `enable_loop` 不证明对应求解路径已执行。
使用独立安装目录时，运行环境还需包含 GTSAM 及其依赖库所在目录。
