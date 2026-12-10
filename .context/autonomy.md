# Autonomy Context（本次会话）

> 范围：Habitat AutoSim **nav** + `task.launch` 闭环；全局规划、局部 SanD、真值 `/map`。  
> 场景：`2azQ1b91cZZ` · 机器人 `turtlebot3_burger`。  
> 容器：SpaceHero · 源码 `/workspace/autonomy`（宿主编译树同路径）。  
> 日期：2026-12-07（占用栅格后续约定见 [autosim.md](autosim.md)）。

---

## 1. 一句话

仿真出机器人与环境，**规划 + 控制 + 任务**走 `task.launch`；局部跟踪用 **PolicyController / SanD**，全局路径本次改为 **NavFn**，因为 FAR 在占用起点上一直 `code=54`，FollowPath 进不去。

---

## 2. 栈怎么拼

| 层 | 谁负责 | 不负责 |
|----|--------|--------|
| AutoSim `-m nav` | 机器人、场景、GT `/map`、`map→odom`、传感、`/cmd_vel` | 规划、控制、BT |
| `task.launch` | `autonomy.planning` + `autonomy.control` + `autonomy.task` | 仿真 |
| Autoviz | 显示 `/map`、路径、机器人 | 发图、规划 |

```
AutoSim (Habitat)
    /map  /scan  /tf  /odom  /camera/depth  ← /cmd_vel
         │
task.launch
    planning  →  /compute_path_to_pose
    control   →  FollowPath  (policy_controller → SanD)
    task      →  navigate_to_pose.xml  ← Autoviz 2D Goal
```

启动（容器内，仓库根 `/workspace/autonomy`）：

```bash
python3 src/autonomy/autosim/scripts/run.py -m nav -b habitat -s 2azQ1b91cZZ

# 另开终端
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/task/launch
autolink launch start task.launch

./build/autonomy/bin/autoviz --config src/autonomy/autoviz/config/navigation.autoviz
```

场景 id 必须是完整 **`2azQ1b91cZZ`**，截成 `2azQ1b91c` 会加载失败。  
`-r autosim_robot.yaml` 只覆盖机器人传感，**不能**代替 `-m nav`。  
脚本不要写进 `autosim/` 包。

---

## 3. 全局规划 vs 局部控制

| 角色 | 插件 id | 作用 |
|------|---------|------|
| 全局路径 | **`navfn_planner`**（本次从 FAR 切过来） | `ComputePathToPose` → Autoviz 全局线 |
| 局部跟踪 | **`policy_controller`** | FollowPath；SanD ONNX + 样条跟踪（默认 NMPC） |

SanD **不是**全局规划器。没有 `nav plan ok` 就不会 `nav follow start controller=policy_controller`，扩散轨迹也不会发。

成功日志应类似：

```
nav plan try planner=navfn_planner from=(…) to=(…)
nav plan ok
nav follow start controller=policy_controller
```

---

## 4. 配置入口（谁真正生效）

`task.launch` 里 planning 用 **`--conf=autonomy.pb.txt`**。BT 默认 planner 来自 **task 模块** `navigator.pb.txt`。

| 文件 | 字段 | 本次意图 | 注意 |
|------|------|----------|------|
| `system/conf/autonomy.pb.txt` | `default_planner_id` | `navfn_planner` | planning 进程读这个 |
| `planning/conf/planner.pb.txt` | `planner_plugins` | 已含 `navfn_planner` | 插件列表 |
| `task/conf/navigator.pb.txt` | `default_planner_id` | 应与上面一致 | **树里可能仍是 `far_planner`**，BT 会按这个 id 调规划 |
| 同上 | `default_controller_id` | `policy_controller` | FollowPath |
| `system/conf/exploration.pb.txt` | FAR | **不要改** | 探索仍用 Vista/FAR |

**改 conf 后必须拷到 install**，否则 `LoadModuleConf` 先命中 install：

```
install/autonomy/share/autonomy/task/conf/navigator.pb.txt
install/autonomy/share/autonomy/system/conf/autonomy.pb.txt
```

改 `.so` 后同样要 install，并 **重启 `task.launch`**。

---

## 5. FAR `code=54`（已修，仍建议 navfn 做 E2E）

日志特征：

```
nav plan try planner=far_planner from=(…) to=(…)
FAR_ROUTE_START_UNSAFE … clearance=0 cell=2 footprint_inflated=0
nav plan result planner=far_planner code=54
VISTA_GRAPH publish nodes=81 edges=596 route=0
nav rate first_plan_failed → backup / spin → bt FAILURE
```

`54` = `PLANNER_BLOCKED_START`。图有节点，但 **route=0**，FollowPath / SanD 不跑。

### 5.1 原因

1. `far_planner.cpp` 在 `CreateRoute` **之前**用 `StartEscapable` 直接拒绝。Habitat GT 上机身常压在 lethal 格上。  
2. `FindStartAnchor` 原先：中心格 occupied 直接空；只要 `PoseSafe`；半径 0.6 m。家具盘 > 0.6 m 或邻格不够满半径净空时仍失败。  
3. PlannerServer 对 FAR **跳过** `MaybeSnapOccupiedStart`（留给 FAR 自己 snap）。

### 5.2 代码（保留）

`far_planner.cpp`：先 `CreateRoute`；失败且仍不可逃逸才 `BLOCKED_START`。

`graph_planner.cpp` · `FindStartAnchor`：

- 中心 occupied 也搜邻格  
- 半径 **4 m**  
- 先 `PoseSafe`，再最近 **free**  
- 再失败：8 m 内最近 **图节点** 作 `route_start`，路径 prepend 真实起点  

日志：`FAR_ROUTE_START_ESCAPE`。单测：`autonomy_native_far_planner_test`、`autonomy_far_incremental_graph_test`。

Habitat 走廊里 FAR 仍可能因占用语义失败，故全局线改 NavFn。NavFn 会走 `MaybeSnapOccupiedStart`（1.5 m）。

---

## 6. PolicyController / SanD（局部）

- 缓冲观测 → 对齐 → `PredictTwist` → 安全层  
- `ACTION_SPACE_SAND_PLANNER`；B-spline `Q0=0`；ESDF critic  
- 跟踪：`NativeSplineTracker`（默认 NMPC）；`max_feedback_age` 来自 `max_obs_age`  
- `base_link` / `base_footprint` 别名；无 odom 时 twist 置零；stamp 0 → `NowTime()`  
- 可视化：`/policy_controller/optimal_path`、`/candidate_trajectories`（镜像到 `/mppi_controller/*` 给现有 Autoviz）

Toy sidecar `candidates: 8`。ONNX 测试需 `install/setup.bash`。

---

## 7. 真值 `/map`（现象与方向）

详细最终约定写在 **[autosim.md](autosim.md)**。这里只记本次踩过的坑。

| 现象 | 原因 | 不要做 |
|------|------|--------|
| Autoviz 没有全局图 | 默认会话画 `/overall/map` 点云；CPU Habitat 环视常为空 | 以为 `-m nav` 不发 `/map` |
| 大黑矩形 + 零星灰块 | 只用 navmesh AABB，内墙没有 | 把这当户型 |
| 紫底 + 水平噪带 | 语义 PLY **Y-up 未转到** ROS：`(x,y_up,z)→(x,-z,y)` | Autoviz 用 **costmap** scheme 看 GT `/map` |

`mp3d.scene_dataset_config.json`：GLB `up=[0,0,1]`，语义 PLY `semantic_up=[0,1,0]`。

占用流水线（与 autosim.md 对齐）：

1. `pathfinder.get_topdown_view`，**多高度**取 navigable 最多的一层  
2. navigable → `0`，其余 → `100`  
3. PLY 墙只 stamp 到 **非 free**（禁止盖走廊）  
4. 无点云时 occupied 格 seed `/overall/map`

Autoviz：Fixed Frame = `map`；OccupancyMap **color_scheme = `map`**。  
紫 = costmap **unknown**，不是户型。

---

## 8. 运行环境坑

| 问题 | 处理 |
|------|------|
| Autoviz `:0` 无授权 | `xhost +local:`，对齐 GDM 的 `~/.Xauthority` |
| `run_autonomy.py` GPU / NVML | 驱动与 userspace 不一致则跳过 GPU；`LIBGL_ALWAYS_SOFTWARE` 必须在镜像名 **之前** |
| Habitat `gpu=-1` | `libcuda` 坏/stub；日志会写 recreate `--gpus all` |
| EGL 禁止软件渲染 | 全景点云空；栅格仍应来自 navmesh |
| `libQt6WebSockets.so.6` | 容器内装 `libqt6websockets6`（重建 overlay 会丢） |
| 改库未进进程 | cmake install + **重启** `task.launch` |
| costmap 先 20×20 origin 0 | StaticLayer 到图后才 resize（本场景约 861×508，origin≈(-10.5,-13.7)） |

---

## 9. 关键文件

### 规划 / 任务

| 路径 | 本次 |
|------|------|
| `planning/planner/far_planner/far_planner.cpp` | 取消提前 `BLOCKED_START` |
| `planning/planner/far_planner/graph_planner.cpp` | 起点锚点 + 图节点回退 |
| `planning/planner/navfn/` | 全局路径实现 |
| `planning/planner_server.cpp` | 非 FAR 才 `snap_start`；FAR 图可视化 |
| `task/conf/navigator.pb.txt` | BT 默认 planner / controller |
| `system/conf/autonomy.pb.txt` | `task.launch` planning/control |
| `task/launch/task.launch` | planning + control + task |
| `task/navigation/navigation.cpp` | blackboard `default_planner_id` |

### 控制 / SanD

| 路径 | 本次 |
|------|------|
| `control/controller/policy_controller/` | SanD 推理、样条、可视化 |
| `control/testdata/sand_planner/autosim_nav.yaml` | AutoSim overlay（不进 autosim 包） |
| `control/controller/policy_controller/README.md` | 闭环说明 |

### 仿真 / 可视化

| 路径 | 本次 |
|------|------|
| `autosim/scene/map.py` | `/map` 生成、PLY 轴、paint 墙 |
| `autosim/backends/habitat/simulator.py` | `semantic_ply_path`、navmesh 栅格 |
| `autosim/runtime/runner.py` | nav 发布 `/map`、首次 OccupancyGrid 日志 |
| `autoviz/config/navigation.autoviz` | `/map` OccupancyMap |
| `autoviz/config/default.autoviz` | 补了 `/map`（默认原只画 `/overall/map`） |

占用栅格文件表以 [autosim.md §6](autosim.md) 为准。

---

## 10. 验证清单

```bash
# FAR（改规划后）
cmake --build /workspace/autonomy/build/autonomy --target \
  autonomy_planning autonomy_native_far_planner_test \
  autonomy_far_incremental_graph_test -j$(nproc)
cmake --install /workspace/autonomy/build/autonomy --prefix \
  /workspace/autonomy/install/autonomy

# 占用栅格
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  src/autonomy/autosim/tests/test_map.py -q
```

现场：

1. AutoSim 日志：`mode=nav`，`map OccupancyGrid /map … occupied=…`（unknown 不要铺满 AABB）。  
2. `task.launch`：`nav plan try planner=navfn_planner`（若仍是 `far_planner`，查 `navigator.pb.txt` 与 install）。  
3. 成功：`nav plan ok` → `nav follow start controller=policy_controller`。  
4. Autoviz：白房间 + 黑障碍；机器人在 **free** 上；全局线来自 NavFn。  
5. 失败：连续 `code=54` / `route=0` → 全局没出路径，SanD 不会动。

---

## 11. 勿回归

1. **不要**把 SanD 当全局规划器。  
2. **不要**在 FAR `CreateRoute` 前用 `StartEscapable` 直接 `54`。  
3. **不要**让 BT 的 `default_planner_id` 与 planning conf 一个 FAR、一个 NavFn 而不自知。  
4. **不要**改 `exploration.pb.txt` 的 FAR（探索栈）。  
5. **不要**往 `autosim/` 堆验证脚本。  
6. **不要** `git add -f` 数据/权重；**不要**未请求就 commit。  
7. **不要**用 Autoviz **costmap** scheme 判断 GT `/map`。  
8. **不要**让 PLY 墙覆盖 navmesh **free=0**（走廊会黑掉）。  
9. **不要**把语义 PLY 当已是 ROS 轴（必须 Y-up → `(x,-z,y)` 或按 span 检测）。  
10. Autoviz 保持通用，不为某一插件写死显示。

---

## 12. 话题速查（本闭环）

| 话题 | 内容 |
|------|------|
| `/map` | GT OccupancyGrid（仅 nav） |
| `/overall/map` | 场景点云 |
| `/goal_pose` | Autoviz 2D Goal → 导航 |
| `/compute_path_to_pose` | 全局规划 action |
| `/follow_path` | 局部跟踪 |
| `/cmd_vel` | 控制输出 |
| `/policy_controller/optimal_path` | SanD 选中样条 |
| `/candidate_trajectories` | SanD 候选带 |
| `/global_costmap` · `/local_costmap` | 规划/控制代价图（配色 ≠ GT `/map`） |

---

## 13. 和 autosim.md 的分工

| 文档 | 写什么 |
|------|--------|
| **本文** | 导航闭环：planner / controller / BT / FAR-54 / NavFn / SanD / 怎么跑 |
| [autosim.md](autosim.md) | `/map` 栅格值、楼层搜索、paint 规则、nav vs slam、GPU |

改占用栅格时先读 autosim.md，避免把已废弃的「unknown 填 AABB」或「墙盖 free」加回去。
