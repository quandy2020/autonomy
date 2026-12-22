# 04 · 后端

五种 `habitat.backend` 实现同一 `WorldBackend` 契约；差异在场景表示与传感实现。

| 相关 | 链接 |
|------|------|
| 架构 | [02](02_architecture.md) |
| Isaac 专章 | [07](07_isaac.md) |

---

## 1. 对照

| | Habitat | Fake | Isaac | MuJoCo | Gazebo Sim |
|--|---------|------|-------|--------|------------|
| 配置 | `config/habitat.yaml` 等 | `config/fake.yaml` | `config/isaac.yaml` | `config/mujoco.yaml` | `config/gzsim.yaml` |
| 场景 | GLB / MP3D / scenario OBJ | scenario 体素 | USD（`usd/`） | scenario → MJCF 墙盒，或 `.xml` | scenario → SDF 墙盒，或 `.sdf` |
| 步进 | Habitat 物理 / 渲染 | 逻辑步进 | Kit + 可选 PhysX | `mj_step` + mocap 位姿 | `ign gazebo` server + `set_pose` |
| RGB-D | Habitat 传感器 | 针孔 raycast | Replicator Camera | Renderer（EGL）/ `mj_ray` 回退 | SDF 墙盒针孔 raycast |
| 激光 | `cast_ray` | 栅格 / 几何命中 | 标注器或占位 | `mj_ray` | SDF 墙盒射线 |
| 真值地图 | navmesh / 环视 PLY | FakeMap | `rooms.json` + USD 点云 | FakeMap（scenario） | FakeMap（scenario） |
| 包路径 | `backends/habitat/simulator.py` | `backends/fake/{world,map,sensor}` | `backends/isaac/*` | `backends/mujoco/{world,scene}` | `backends/gzsim/{world,scene}` |
| capabilities | 默认（surround/navmesh） | `FAKE_CAPABILITIES` | 默认 + PhysX/USD 私有 | `MUJOCO_CAPABILITIES` | `GZSIM_CAPABILITIES` |

后端之间 **禁止** 互相 import；共享逻辑放在 `scene/`、`bridge/`。

---

## 2. Habitat

- 实现：`backends/habitat/simulator.py`（`Simulator`）。
- 适合数据集回放与 navmesh 占据。
- URDF：默认只解析外参 / TF / `/robot_description`（Autoviz RobotModel）。
  `robot.instance: true` 或 `sensors.chase.enabled` 时挂 kinematic AO；
  chase 仅在第三人称渲染时显示 mesh，自车 RGB-D 不被挡。
- 可选相机：`sensors.topdown`（全局正交俯视）、`sensors.chase`（身后跟随）；
  见 [08](08_map_and_viz.md)。
- 真值点云：优先 `map.ply.source`（MP3D `*_semantic.ply`），否则环视 ray-cast。
- 动态行人：CPU `Traffic` + 可选 TrackVLA 式 SMPL-X（`humanoids/`）；见 [14](14_habitat_humanoids.md)。配置：`BACKEND=habitat PEOPLE=1`。
- Atlas 验证配置：`habitat + MODE=slam [13](13_atlas_validation.md)。

| 文件 | 作用 |
|------|------|
| `simulator.py` | 场景、传感、URDF AO、topdown / chase |
| `humanoids/assets.py` | 发现 URDF + motion pkl |
| `humanoids/controller.py` | walk/stop gait |
| `humanoids/actor.py` | 单人 kinematic AO |
| `humanoids/sync.py` | `HumanoidSync`（Traffic → AO） |

---

## 3. Fake

- 无外部引擎，CI 友好。
- `FakeWorld` + `Map`/`Sensor`：全部在 `backends/fake/`。
- `capabilities`：关闭 surround/panorama/navmesh sample；开启 `fallback_camera_tf`。
- 动态 `obstacle` / `pedestrian` 由 Runner 推进，激光取更近命中。

---

## 4. Isaac

一文件一职责（模块名对齐 isaacsim 惯用词）：

| 文件 | 类型 | 作用 |
|------|------|------|
| `app/` | — | Kit AppLauncher / SimulationApp · seed/pause/录屏 |
| `transforms.py` | — | map 系 ↔ 世界位姿 |
| `stage.py` | `SceneStage` | 打开舞台 · 机器人 Xform · 网格点云 |
| `sensors.py` | `SensorSuite` | RGB-D · RTX Lidar · surround |
| `physics.py` | `PhysicsContext` | PhysX · 场景碰撞 |
| `articulation.py` | — | 通用 Articulation 辅助 |
| `robots/wheeled.py` | `WheeledDrive` | 差速轮速驱动 |
| `randomization.py` | — | 光照 / 行人外观随机 |
| `people.py` | `PeopleSync` | CPU Traffic → USD 行人 |
| `animation.py` | `PeopleAnimator` | UsdSkel walk / idle |
| `world.py` | `IsaacWorld` | WorldBackend 组装 |

可选 ONNX 运控在共享层 `robot/policy/`（非 Isaac 私有）。细节见 [07](07_isaac.md)。

---

## 5. MuJoCo

- 依赖：`pip install -e ".[mujoco]"`（`mujoco>=3.1`）。
- 默认把 `habitat.scenario` 占据栅格合并成 MJCF 墙盒；`habitat.path` 指向 `.xml` 时直接加载该 MJCF。
- 轮式机器人用 mocap body，位姿由 Runner 的差速植物写入（与 Fake 相同契约）。
- 关节臂（`config/manip_mujoco.yaml`）：MJCF hinge 运动学保持，订阅 `JointTrajectory`，发布 `/joint_states`（Autoviz RobotModel）。
- 2D/3D 激光走 `mj_ray`；RGB-D 优先 `mujoco.Renderer`（`MUJOCO_GL=egl`），失败则回退针孔 `mj_ray`。深度为相机 Z，与 Runner 反投影一致。
- `render_chase` / `render_topdown` 用自由相机出第三人称和俯视 RGB。
- 动态障碍 / 行人写入 mocap 圆柱，并与 `Traffic.nearest_batch` 融合。
- `habitat.path` 为 `.xml` 时，`/map` 由该 MJCF 墙盒栅格化，不再沿用 posts 占据图。
- YAML spawn 若落在占据格，会挪到最近空闲格（`ensure_lidar_spawn`），避免射线从墙体内发出。
- 启动：`python3 src/autonomy/autosim/scripts/run.py -b mujoco -m nav`

---

## 6. Gazebo Sim

- 依赖：系统包 `ignition-fortress`（`ign gazebo`）。Python 扩展 `autosim[gzsim]` 仅文档化。
- 默认把 `habitat.scenario` 占据栅格合并成 SDF 墙盒；`habitat.path` 指向 `.sdf` / `.world` 时加载该世界。
- 无头 server：`ign gazebo -s -r`；位姿经 `/world/<name>/set_pose` 写入名为 `robot` 的模型。
- 2D/3D 激光与 RGB-D 对同一套 SDF 墙盒做针孔 / 平面射线（本环境 Fortress GPU 传感器不稳定）。
- YAML spawn 若落在占据格，会挪到最近空闲格（`ensure_lidar_spawn`）。
- 启动：`python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav`

---

## 7. 扩展检查清单

1. 在 `backends/<name>/` 实现 `WorldBackend`（按需声明 `capabilities`）。  
2. `register("name", create)` — **不要**改 Runner 按名字分支。  
3. `config/settings.py` 允许该 backend 字符串。  
4. 增加 `config/<name>.yaml`。  
5. 补 [09 测试](09_testing.md) 与本文表格一行。
