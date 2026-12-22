# AutoSim · MuJoCo 后端

> 接入日期：2026-12-22。  
> 契约：与 Habitat / Fake / Isaac 相同的 `WorldBackend`；Runner 不按后端名分支。

---

## 1. 启动

```bash
pip install -e "src/autonomy/autosim/.[mujoco]"   # 或容器内已装 mujoco>=3.1
python3 src/autonomy/autosim/scripts/run.py -b mujoco -m nav
python3 src/autonomy/autosim/scripts/teleop.py
python3 src/autonomy/autosim/scripts/stop.py
```

自定义 MJCF：

```bash
python3 src/autonomy/autosim/scripts/run.py -b mujoco -m nav \
  -s src/autonomy/autosim/config/mujoco/room.xml
```

---

## 2. 场景来源

| 条件 | 行为 |
|------|------|
| `habitat.scenario.enabled` | 占据体素 → 合并墙盒 → 生成 MJCF |
| `habitat.path` 为 `.xml` | 直接加载该 MJCF |
| 二者皆无 | 校验失败 |

CLI 对 `mujoco` 不注入默认 MP3D 场景。非 `.xml` 路径会被忽略，继续用 scenario。`.xml` 场景的占据图从 MJCF 墙盒生成。

---

## 3. 传感与地图

| 项 | 实现 |
|----|------|
| 位姿 | 轮式：mocap body `robot`，由 Runner `set_pose` 写入；占据格 spawn 会 `ensure_lidar_spawn` |
| 关节臂 | `config/manip_mujoco.yaml` + `config/mujoco/test_arm.xml`：hinge `qpos` 运动学保持，跳过 `mj_step`；`/joint_states` 出、`/arm_controller/joint_trajectory` 入 |
| 2D/3D 激光 | `mj_ray`（排除机器人 body）+ `Traffic.nearest_batch` |
| RGB-D | `mujoco.Renderer` + `MUJOCO_GL=egl`；失败则针孔 `mj_ray`。深度为相机 Z |
| chase / topdown | `render_chase` / `render_topdown` 自由相机 |
| `/map` `/overall/map` | scenario：`FakeMap`；`.xml`：墙盒栅格化。capabilities 关闭 navmesh sample |
| 动态障碍 / 行人 | MJCF mocap 圆柱 + `Traffic.nearest_batch` |

---

## 4. 关键文件

| 路径 | 职责 |
|------|------|
| `autosim/backends/mujoco/world.py` | `MujocoWorld` |
| `autosim/backends/mujoco/scene.py` | occupancy → MJCF |
| `config/mujoco.yaml` | 平台基座 |
| `config/mujoco/room.xml` | 示例房间 |
| `config/manip_mujoco.yaml` | test_arm 植物（automanip） |
| `config/mujoco/test_arm.xml` | 2-DOF hinge 臂 |
| `tests/test_mujoco.py` | 注册 / 激光 / 地图 / 臂关节 |

---

## 5. 能力标志 `MUJOCO_CAPABILITIES`

- `surround` / `panorama` / `navmesh_map_sample`：关  
- `fallback_camera_tf`：开  
- `serialize_sensors`：关  

---

## 6. 验证

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/autonomy/autosim/tests/test_mujoco.py \
  src/autonomy/autosim/tests/test_backend.py \
  src/autonomy/autosim/tests/test_config.py \
  src/autonomy/autosim/tests/test_articulation.py -q
```

机械臂植物：

```bash
python3 src/autonomy/autosim/scripts/validate_manip_mujoco.py
python3 src/autonomy/autosim/scripts/run.py \
  -c src/autonomy/autosim/config/manip_mujoco.yaml
```
