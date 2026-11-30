# 6. Cartographer 2D

三条独立终端：数据（或仿真）→ Cartographer → Autoviz。两条 launch **不要同时开**。Lua 细节：[Cartographer 指南](../../../docs/source/06_Localization/07_cartographer/guide.md)。

| | 数据集 | 仿真 |
|--|--|--|
| 做什么 | 播 Museum record | Habitat TurtleBot3 |
| launch | `localization_cartographer.launch` | `localization_cartographer_autosim.launch`（只起定位） |
| 激光 | `/echoes_1` | `/scan` |
| 工作目录 | launch 在源码包根，其余在仓库根 | 同左 |

- **仓库根** `/workspace/autonomy`：AutoSim、回放、Autoviz
- **源码包根** `/workspace/autonomy/src/autonomy`：`autolink launch …`

Cartographer 终端先执行一次：

```bash
source /workspace/autonomy/install/setup.bash
cd /workspace/autonomy/src/autonomy
mkdir -p data/maps
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export LD_LIBRARY_PATH="/workspace/autonomy/build/autonomy/lib:${LD_LIBRARY_PATH:-}"
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
```

---

## 1. 数据集（Museum）

| 终端 | 目录 | 命令 |
|------|------|------|
| 1 | 源码包根 | `autolink launch start localization_cartographer.launch` |
| 2 | 仓库根 | `autolink recorder play …` |
| 3 | 仓库根 | `autoviz --config …/cartographer.autoviz` |

```bash
# 终端 1
cd /workspace/autonomy/src/autonomy
autolink launch start localization_cartographer.launch

# 终端 2（等 Cartographer backend started）
cd /workspace/autonomy
autolink recorder play -a -r 1.0 -f \
  data/records/cartographer/cartographer_paper_deutsches_museum.record

# 终端 3
cd /workspace/autonomy
./build/autonomy/bin/autoviz \
  --config src/autonomy/autoviz/config/cartographer.autoviz
```

Autoviz：Fixed Frame = `map`，视距拉到几十米。约 10 帧后出 `/map`。冒烟把 `-r 1.0` 改成 `-r 5`。不要 `--loop`。

| 显示 | 话题 |
|------|------|
| OccupancyMap | `/map` |
| TrackedPose | `/tracked_pose` |
| Trajectory | `/trajectory` |
| TF | `map → odom → base_link → horizontal_laser_link` |

停：终端 2 Ctrl-C，再 `autolink launch stop localization_cartographer.launch`。地图：`src/autonomy/data/maps/cartographer.pbstream`。

---

## 2. 仿真（AutoSim）

launch **不**启动仿真。默认场景 `kEZ7cmS4wCh`。

| 终端 | 目录 | 命令 |
|------|------|------|
| 1 | 仓库根 | `python3 src/autonomy/autosim/scripts/run.py` |
| 2 | 源码包根 | `autolink launch start localization_cartographer_autosim.launch` |
| 3 | 仓库根 | `autoviz --config …/cartographer.autoviz` |
| 4（可选） | 仓库根 | `python3 src/autonomy/autosim/scripts/teleop.py` |

```bash
# 终端 1
cd /workspace/autonomy
python3 src/autonomy/autosim/scripts/run.py

# 终端 2（等 Habitat 窗口起来）
cd /workspace/autonomy/src/autonomy
autolink launch start localization_cartographer_autosim.launch

# 终端 3
cd /workspace/autonomy
./build/autonomy/bin/autoviz \
  --config src/autonomy/autoviz/config/cartographer.autoviz

# 终端 4（可选，走动建图）
cd /workspace/autonomy
python3 src/autonomy/autosim/scripts/teleop.py
```

换场景加 `-s zsNo4HB9uLZ`。Autoviz 视距收到十几米；激光在 `laser_link`。

若日志一直 `Queue waiting for data: (0, /scan)`，先确认扫描不是全 `inf`：

```bash
timeout 5 autolink channel echo /scan --once
```

停：`autolink launch stop localization_cartographer_autosim.launch`，再仿真终端 Ctrl-C。

---

## 3. 真机轮速 + IMU（可选）

源码包根：

```bash
autolink launch start localization_cartographer_ekf.launch
timeout 10 autolink channel echo /odometry/filtered --once
```

改频道：`conf/cartographer/wheel_imu_ekf.yaml`、`robot_2d_ekf.lua`。调参：`autonomy/localization/tools/tune_cartographer.py`。停：`autolink launch stop localization_cartographer_ekf.launch`。
