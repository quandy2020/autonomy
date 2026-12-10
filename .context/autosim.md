# AutoSim Context（本次会话结论）

> 范围：Habitat nav 模式下真值 OccupancyGrid `/map`、TF、相机/深度、GPU 回退。  
> 场景验证：`2azQ1b91cZZ` + `turtlebot3_burger`。  
> 日期：2026-12-07。

---

## 1. 目标与模式

| 模式 | OccupancyGrid `/map` | TF `map→odom` | 谁拥有地图 |
|------|----------------------|---------------|------------|
| **nav** | AutoSim 发 GT | AutoSim 发 | 仿真真值 |
| **slam** | **不发** | **不发**（留给定位） | Cartographer / Atlas 等 |

强制规则（`runner.py`）：

- `mode=slam` → `map_grid_publish=False`，`publish_map_odom=False`
- `mode=nav` → 二者跟随 `habitat.map.publish`（preset 会打开）

启动：

```bash
python3 src/autonomy/autosim/scripts/run.py -m nav -b habitat -s 2azQ1b91cZZ
python3 src/autonomy/autosim/scripts/stop.py
```

---

## 2. OccupancyGrid 语义（最终约定）

### 2.1 栅格值

| 值 | 含义 | Autoviz `map` 配色 |
|----|------|-------------------|
| `0` | free（navmesh 可行驶） | 白 |
| `100` | occupied（非可行驶 / 墙） | 黑 |
| `-1` | unknown（仅 PLY 兜底路径可能出现） | 青灰 `0x708986` |

**navmesh 主路径最终语义**：可行驶 → `0`，非可行驶 → `100`（无 unknown 填整幅 AABB）。

### 2.2 坐标系

- Habitat：Y-up；`map_y = -Habitat_Z`
- `get_topdown_view` 行 0 = min Habitat-Z = max map-y → **行翻转** `[::-1, :]`
- `origin_y = -(origin_z + height * resolution)`

### 2.3 Autoviz 注意

- Color Scheme 必须用 **`map`**，不要用 `costmap`（costmap 下 free=`0` 透明，地图像被挖空）
- 默认 Alpha≈0.7；黑墙在深色背景下对比弱，主要靠白 free 看户型
- 可叠 `/overall/map` 点云；CPU Habitat 全景为空时会用 occupied 中心点 seed

---

## 3. `/map` 生成流水线（最终）

入口：`Map.sample()` → `autosim/scene/map.py`

```
1. 优先 Habitat pathfinder.get_topdown_view
2. 在多个 floor 候选高度上切片，取 navigable 格子最多的一层
3. navigable → 0，其余 → 100
4. 可选：PLY / 全景点云 project_grid(fill_unknown=False, mark_floors=False)
5. paint_occupied_onto：只盖非 free 格，绝不覆盖 navmesh free
6. 无 navmesh 时跳过「整图 fill_unknown=True」的 PLY 栅格
```

### 3.1 楼层高度搜索（关键）

Mesh 精修后的 `floor_y` 可能略偏离 navmesh（例：`0.776`），单一切片会只剩几千 free，Autoviz 呈「稀疏碎片」。

候选高度来源：

1. `simulator.navmesh_floor_y()`（snap 到 navmesh）
2. `simulator.floor_y`
3. `pathfinder.get_random_navigable_point()[1]`

每个候选再试 `±0.05 / ±0.10 / ±0.20`，保留 **navigable 计数最大** 的切片。

验证量级（`2azQ1b91cZZ`）：

| 状态 | free | occupied | 现象 |
|------|------|----------|------|
| 错误楼层 `floor_y≈0.776` | ~5803 | ~431k | 稀疏灰岛 |
| 正确搜索后 | ~97k | ~340k | 完整白底户型 |

### 3.2 墙点绘制

```python
# paint_occupied_onto
paint = grid[dst_r, dst_c] != 0   # 禁止覆盖 free=0
grid[dst_r[paint], dst_c[paint]] = 100
```

PLY 墙点常落在地板上；若允许覆盖 free，走廊会被涂黑，机器人看起来像在地图外。

`simulator.navmesh_occupancy_grid()` **委托** `Map.project_grid_from_navmesh`，避免两套楼层逻辑漂移。

---

## 4. 问题演进与结论（按现象）

### 4.1 地图整片黑 / 机器人像在图外

| 错误做法 | 后果 |
|----------|------|
| 非可行驶全填 `100`，再 `fill_unknown` 墙点盖 free | 房间实心黑；free 被吃光 |
| Autoviz：`0`=白、`100`=黑 | 大片黑 = occupied，不是「显示坏了」 |

**结论**：保留 navmesh free；墙只 stamp 到非 free。

### 4.2 青灰大方块 + 稀疏浅色碎块

| 错误做法 | 后果 |
|----------|------|
| 非可行驶用 `-1` unknown | AABB 青灰底板占满视野 |
| 墙只画 free 边界 / 过少 occupied | 轮廓弱；再叠 costmap 更像「不完整」 |
| `floor_y` 切偏 | free 只剩 ~5k 岛屿 |

**结论**：navmesh 路径用 `0/100`；楼层高度搜索；Autoviz 用 `map` scheme。

### 4.3 中间尝试（已废弃，勿回退）

1. 非可行驶 → unknown，再 free 邻域升墙  
2. 墙 `fill_unknown=False` 但仍覆盖 free  
3. 墙只画 free 边界（occupied 过少）  
4. crop 到 known bbox（本场景 free 铺满 bounds，几乎无收益）

---

## 5. 其它相关修复（同会话）

### 5.1 TF

- slam：**禁止** AutoSim 发 `map→odom`，避免与 localizer 打架  
- nav：AutoSim 发 drift-corrected `map→odom`

### 5.2 相机 / 深度

- Habitat 里 lidar 与 camera 序列化同会话；深度饥饿时用 round-robin / 合并观测  
- RGB/Depth 对齐经 `align_camera_image`；深度 NaN/Inf → 0

### 5.3 GPU / EGL

- 宿主 `libcuda` 异常或 0 字节 stub → 设 `AUTOSIM_HABITAT_GPU=-1`（CPU）  
- `run.py` / `prepare_habitat_gpu_env` 检测后回退；日志会提示 recreate container with `--gpus all`

### 5.4 `/cmd_vel` 与锁

- 多实例：`scripts/stop.py` 清锁再启  
- 勿对仍持锁的进程再 `run.py`（会报 already running）

---

## 6. 关键文件

| 路径 | 职责 |
|------|------|
| `autosim/scene/map.py` | navmesh 切片、楼层搜索、`paint_occupied_onto`、`sample` |
| `autosim/backends/habitat/simulator.py` | `navmesh_floor_y`、`navmesh_occupancy_grid`、相机/GPU |
| `autosim/runtime/runner.py` | nav/slam 发布策略、warmup_map、OccupancyGrid 日志 |
| `autosim/runtime/presets.py` | mode 预设（`map.publish` / TF） |
| `autosim/bridge/messages.py` | `encode_occupancy_grid` |
| `autosim/config/habitat.yaml` | `map.grid` / `map.ply` 通道与分辨率 |
| `autosim/tests/test_map.py` | navmesh free/occ、paint 保 free |
| `autoviz/.../map/map_display.cpp` | RViz 对齐配色（map/costmap/raw） |

---

## 7. 验证清单

```bash
# 单测
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/autonomy/autosim/tests/test_map.py -q

# nav 启动后日志应类似：
# map OccupancyGrid /map … free≈9xxxx occupied≈3xxxxx unknown=0
python3 src/autonomy/autosim/scripts/run.py -m nav -b habitat -s 2azQ1b91cZZ
```

现场检查：

1. 机器人落在 **free=0** 格上  
2. Autoviz Map：**白房间 + 黑障碍**，非整幅青灰/稀疏岛  
3. Color Scheme = `map`  
4. slam 模式无 AutoSim `/map` 与 `map→odom` 抢发  

---

## 8. 勿回归清单

1. **不要**用 `fill_unknown=True` 的 PLY 栅格覆盖 navmesh free  
2. **不要**在 `paint_occupied_onto` 里写入 `grid==0`  
3. **不要**只用原始 `floor_y` 做单次 `get_topdown_view`（必须搜索 densest slice）  
4. **不要**在 slam 模式发 GT `/map` 或 `map→odom`  
5. **不要**把 Autoviz Map 默认改成 costmap scheme 来看 GT `/map`  
6. `simulator.navmesh_occupancy_grid` 与 `Map.project_grid_from_navmesh` 保持同一套楼层逻辑  

---

## 9. 话题速查（nav）

| 话题 | 内容 |
|------|------|
| `/map` | GT OccupancyGrid（navmesh） |
| `/overall/map` | 点云（PLY / 全景；可空则 seed occupied） |
| `/tf` | 含 `map→odom`（仅 nav） |
| `/cmd_vel` | 速度订阅 |
| `/scan` · `/camera/*` · `/imu` · `/odom` | 传感 |

详细字段见 `autosim/docs/06_topics.md`。
