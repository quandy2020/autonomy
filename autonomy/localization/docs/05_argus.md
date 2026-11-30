# 5. Argus 激光–惯性 Voxel-SLAM

Autolink 节点 `ArgusNode` 把 `/imu`、`/points` 交给 Voxel-SLAM。当前两条 launch 都是纯 LIO：订阅图像但不参与估计。

**每个模块单独起**，不要写进同一条 launch。两条 Argus launch 不要同时开。KITTI 双目不要接 Argus。环境见 [02_setup.md](02_setup.md)；下载见 [03_datasets.md](03_datasets.md)。库与离线 replay：[Argus README](../argus/README.md)、[Voxel-SLAM](../argus/docs/13_voxel_slam.md)。

| | 数据集（Oxford Spires） | AutoSim 仿真 |
|--|--|--|
| 数据 | record / raw 发布器 | Habitat `BACKEND=habitat MODE=slam |
| Argus | `localization_argus.launch` | `localization_argus_autosim.launch`（**只起定位**） |
| Voxel-SLAM | `voxel_slam_default.yaml` | `voxel_slam_autosim.yaml` |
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
| Argus | 1 | 源码包根 | `autolink launch start localization_argus.launch` |
| 回放 | 2 | 见命令 | `autolink recorder play` 或 `python3 -m autonomy.tools.datasets publish` |
| Autoviz | 3 | 仓库根 | `./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/argus.autoviz` |

### 1.1 Argus

等进程起来再播：

```bash
cd /workspace/autonomy/src/autonomy
autolink launch start localization_argus.launch
```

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

冒烟：raw 用 `--max-frames 400`；record 用 `-r 2.0`。`--rate 1.0` 为数据集实时；keble-02 约三千帧 / 5 min。不要 `--loop`。再播前先停播放器，然后 `autolink launch stop localization_argus.launch` 再 start。

raw 发布默认 `/gt/odometry` 与 `/gt/path`（`--no-gt` 可关）。record 真值是 `/gt`。文件优先 `processed/vilens-slam/gt.tum`，否则 `processed/trajectory/vilens-slam-tum.txt`。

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

ATE：估计从原点起步，GT 在测绘系，必须做 SE3 对齐后再报 RMSE。keble-02 离线 LIO 对官方 `gt-tum` 约 **10 cm** RMSE。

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
