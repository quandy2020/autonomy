# 05 · 配置

配置真相：`config/*.yaml` + `autosim/runtime/settings.py` 校验。本节只列稳定约定。

| 相关 | 链接 |
|------|------|
| 话题名 | [06](06_topics.md) |
| 详细使用 | [16](16_usage.md) |
| Isaac 块 | [07](07_isaac.md) |

---

## 1. 平台基座 + 选择器

根目录只留平台 YAML；其余用 CLI / 环境变量选。

| 文件 | 用途 |
|------|------|
| `habitat.yaml` | Habitat-Sim 基座 |
| `fake.yaml` | 无引擎联调基座 |
| `isaac.yaml` | Isaac + USD 基座 |
| `mujoco.yaml` | MuJoCo + scenario / MJCF 基座 |
| `manip_mujoco.yaml` | MuJoCo `test_arm` 植物（关节轨迹） |
| `gzsim.yaml` | Gazebo Sim + scenario / SDF 基座 |
| `robots/<profile>.yaml` | 机器人档案；公共块在 `robots/_base.yaml` |
| `scenes/<scene>.yaml` | 场景路径片段；可用 `AUTOSIM_SCENE_ROOT` 覆盖 |
| `scenarios/coverage/*.yaml` | fake 全覆盖世界（extends fake） |

| 短 | 长 / 环境变量 | 默认 | 作用 |
|----|---------------|------|------|
| `-b` | `--backend` / `BACKEND` | `habitat` | 平台基座 |
| `-m` | `--mode` / `MODE` | `slam` | 建图/导航（map→odom 归属） |
| `-s` | `--scene` / `SCENE` | `kEZ7cmS4wCh` | 场景名 / 路径 / `empty` |
| `-r` | `--robot` / `ROBOT` | `turtlebot3` | 机器人档案 |
| `-p` | `--people` / `PEOPLE` | `0` | 行人 / HuNav |
| `-c` | `--config` | `config/{backend}.yaml` | 自定义基座 |
| `-l` | `--list` | — | 列出可选名称 |

**传感器不走 CLI。** 在 `config/{backend}.yaml` 或 `config/robots/<profile>.yaml` 的 `habitat.sensors.*` 里开关（`enabled`、帧、噪声、频率等）。

```bash
python3 src/autonomy/autosim/scripts/run.py                  # 默认
python3 src/autonomy/autosim/scripts/run.py -m nav -s 17DRP5sb8fy
python3 src/autonomy/autosim/scripts/run.py -b fake
```

启动前可静态检查或打印合并结果（不启动引擎）：

```bash
python3 src/autonomy/autosim/scripts/run.py --check-config
python3 src/autonomy/autosim/scripts/run.py --print-config
python3 src/autonomy/autosim/scripts/run.py -l
```

### 简洁启动

```bash
python3 src/autonomy/autosim/scripts/run.py -s 17DRP5sb8fy -r unitree_go2
python3 src/autonomy/autosim/scripts/run.py -s empty -r google_robot
```

### 新增场景

临时查看可直接传 GLB/USD：

```bash
python3 src/autonomy/autosim/scripts/run.py \
  -s /workspace/autonomy/src/MyScene/MyScene.glb -r unitree_go2
```

反复使用时增加 `config/scenes/<scene>.yaml`：

```yaml
habitat:
  path: ${AUTOSIM_SCENE_ROOT:-/workspace/autonomy/src}/MyScene/MyScene.glb
  # spawn: [0.0, 0.0, 0.0]
```

---

## 2. 根键结构（示意）

```yaml
habitat:
  backend: habitat          # habitat | fake | isaac | mujoco | gzsim
  mode: nav                 # nav | slam
  path: ...                 # 场景路径
  spawn: [x, y, yaw]
  robot: { ... }
  sensors: { lidar_2d, lidar_3d, camera, chase, imu, odom, ... }
  map: { enabled, publish, ply, grid }
  scenario: { enabled, pedestrian, ... }
  humanoids: { enabled, ... }
  isaac: { headless, physics }  # 仅 Isaac
  mujoco: { timestep, block_motion }  # 仅 MuJoCo
  gzsim: { timestep, block_motion }  # 仅 Gazebo Sim
```

路径相对 **autosim 工程根**（含 `config/`、`usd/` 的那一层）。

---

## 3. 常用字段

| 字段 | 含义 |
|------|------|
| `robot.profile` | 档案名；填 URDF / USD / 轮距等 |
| `robot.tf.publish_map_odom` | 由 `MODE` 强制：`nav`=`true`，`slam`=`false`（定位管 map→odom） |
| `robot.truth.*` | 真值 Pose / 可选 Odometry |
| `sensors.*.enabled` | 是否发布该传感器 |
| `sensors.*.rate_hz` | 发布频率门控 |
| `sensors.*.noise` | 高斯 σ |
| `sensors.camera.optical_frame` | 图像帧 id 用光学系；`tf_static` 自动补 `frame → optical_frame` |
| `robot.gait.*` | Unitree 视觉步态（`enabled/style/frequency_hz/stride_rad/...`），只 Drive 关节不动底盘；取值依据见 [17](17_gait_derivation.md) |
| `map.publish` | 是否发 GT 地图；`slam` 默认关 OccupancyGrid |
| `map.ply.source` | 可选外部 PLY（如 MP3D `*_semantic.ply`） |
| `scenario.pedestrian` / `humanoids` | 行人；也可用 `--people 1` |

---

## 4. 机器人档案

`autosim/robot/profiles.py`：`profile` 非空时合并默认 `urdf`、`usd_robot`、`wheel_separation` 等。  
YAML 显式字段优先。机器人档案里的 `habitat.sensors` 会在 `--robot` 时叠到平台基座上。

---

## 5. 校验失败时

`Config.load` / `compose_config` 抛 `ValueError`。对照本表与目标 YAML，再查 `autosim/runtime/settings.py` 中 `validate_*`。
