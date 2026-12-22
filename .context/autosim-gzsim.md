# AutoSim · Gazebo Sim 后端

> 接入日期：2026-12-22。  
> 契约：与 Habitat / Fake / Isaac / MuJoCo 相同的 `WorldBackend`；Runner 不按后端名分支。

---

## 1. 启动

```bash
# 系统包：ignition-fortress（容器内已装）
python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav
python3 src/autonomy/autosim/scripts/teleop.py
python3 src/autonomy/autosim/scripts/stop.py
```

自定义 SDF：

```bash
python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav \
  -s src/autonomy/autosim/config/gzsim/room.sdf
```

---

## 2. 场景来源

| 条件 | 行为 |
|------|------|
| `habitat.scenario.enabled` | 占据体素 → 合并墙盒 → 生成 SDF |
| `habitat.path` 为 `.sdf` / `.world` | 直接加载该世界 |
| 二者皆无 | 校验失败 |

CLI 默认 scene 不注入 MP3D `.glb`。非 SDF 路径会被忽略，继续用 scenario。

---

## 3. 传感与地图

| 项 | 实现 |
|----|------|
| 引擎 | 无头 `ign gazebo -s -r`，独立 `IGN_PARTITION` |
| 位姿 | `/world/<name>/set_pose` 写 `robot`；占据格 spawn 会 `ensure_lidar_spawn` |
| 步进 | `/world/<name>/control` `multi_step` |
| 2D/3D 激光 / RGB-D | SDF 墙盒射线（Fortress GPU lidar 在本容器会崩） |
| `/map` `/overall/map` | `FakeMap`（scenario） |
| 动态障碍 / 行人 | Runner `Traffic.nearest_batch` 融合 |

---

## 4. 关键文件

| 路径 | 职责 |
|------|------|
| `autosim/backends/gzsim/world.py` | `GzsimWorld` |
| `autosim/backends/gzsim/scene.py` | occupancy → SDF |
| `config/gzsim.yaml` | 平台基座 |
| `config/gzsim/room.sdf` | 示例房间 |
| `tests/test_gzsim.py` | 注册 / 激光 / 地图 |

---

## 5. 验证

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/autonomy/autosim/tests/test_gzsim.py \
  src/autonomy/autosim/tests/test_backend.py \
  src/autonomy/autosim/tests/test_config.py::test_load_gzsim_yaml -q
```

`ign service -l` 在 Fortress 上大约要 2s；后端列举服务的 subprocess 超时必须大于这个发现时间，否则会误报 `did not advertise /world/autosim/set_pose`。
