(cartographer-guide)=
# Cartographer 激光 SLAM

## 问题与适用场景

**何时用：** 激光（+ 可选 IMU）为主的 2D/3D 建图或纯定位；需要 `.pbstream` 工作流时。多相机视觉 / LIVO 请转 [Atlas](../08_atlas/guide.md)。



`autonomy/localization/cartographer`：Google Cartographer，经 autolink 提供 2D/3D 建图、纯定位、`/map` 与 `.pbstream`。

公式见 [数学原理](../03_math.md) 的「局部：扫描匹配」与「全局：位姿图」；装配见 [定位架构](../05_architecture.md)。

![一次扫描的路径与三个 launch 的差异](images/fig_cartographer_flow.png)

左边是一条扫描从进入到输出的五段，右边是仓库里三个 launch 的真实差别：Lua 不同、是否
多起一个 autonomy.ekf 进程不同，二进制始终是 autonomy.localization。

---

## 能力与二进制

| 能力 | 说明 |
|------|------|
| 2D / 3D SLAM | 子图 + 扫描匹配 + 位姿图 |
| 纯定位 | 加载冻结 `.pbstream` + `pure_localization_trimmer` |
| 占据栅格 | 节点内嵌 `/map`，由 `publish_occupancy_grid` 控制 |
| 导出 | `.pbstream` 可用；PGM 的离线 CLI 未构建，见下方说明 |

| 二进制 | 作用 |
|--------|------|
| `autonomy.localization` | 主节点；`--localization_mode` 缺省就是 `cartographer` |
| `autonomy.ekf` | 轮速 + IMU 融合，只被 `localization_cartographer_ekf.launch` 拉起 |
| `autonomy.cartographer_benchmark` | 离线基准，不进在线链路 |

两个能力要按源码说清楚：

| 能力 | 现状 |
|------|------|
| 占据栅格 `/map` | 节点内嵌，由 `publish_occupancy_grid = true` 打开（`backpack_2d.lua` 已开） |
| 独立 grid 节点 | `occupancy_grid_node.*` 与 `occupancy_grid_builder` 在源码里，构建产物只有库与测试，没有独立可执行文件 |
| `.pbstream` → PGM | `cartographer/node/pbstream_to_map_main.cpp` 存在，但没写进 `CMakeLists.txt`，当前不产出 CLI |

:::{note}
**当前构建没有 PGM 导出的入口。** 写图的代码在 `map_io.cpp` 与 `pbstream_to_map_main.cpp`，
后者没有对应的构建目标；需要时把它加成一个可执行目标即可，逻辑已经写好了。
:::

---

## 快速开始（Backpack 2D）

```bash
# bag → record
python -m autonomy.tools.rosbag \
~/Downloads/b2-2016-04-27-12-31-41.bag \
-o ./data/records --backpack-2d

# SLAM（内嵌 /map）
export PATH=$PWD/build/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
autolink launch start localization_cartographer.launch

# 等价于直接起二进制：
# autonomy.localization --localization_mode=cartographer \
#   --configuration_directory=autonomy/localization/conf/cartographer \
#   --configuration_basename=backpack_2d.lua \
#   --start_trajectory_with_default_topics=true \
#   --save_state_filename=data/maps/cartographer.pbstream
```

两条命令都要在仓库根执行：`--configuration_directory` 与 `--save_state_filename` 的默认值
都由 `ResolveWorkspacePath` 相对仓库根解析（`localization_main.cpp` 第 241–252 行）。

| 输入 | 类型 |
|------|------|
| `/echoes_1` | MultiEchoLaserScan（`backpack_2d.lua` 里带前导斜杠） |
| `imu` | Imu（`use_imu_data=true`） |
| `tf` / 静态外参 | Transform |

| 输出 | 通道/文件 |
|------|-----------|
| 占据栅格 | `map` |
| 位姿 | `tracked_pose`、TF `map→odom→base_link` |
| 子图 | `submap_list` |
| 图片 | `data/map.pgm`（可配置） |

![Cartographer 2D 地图](images/map.png)

---

## 启动模式

| 场景 | Launch | 配置 | 进程 |
|------|--------|------|------|
| 2D SLAM（入门） | `localization_cartographer.launch` | `backpack_2d.lua` | 1 |
| 2D + 轮速 IMU 融合 | `localization_cartographer_ekf.launch` | `robot_2d_ekf.lua` | 2（`autonomy.ekf` + `autonomy.localization`） |
| Habitat 仿真 | `localization_cartographer_autosim.launch` | `autosim_2d.lua` | 1 |

**纯定位**：先 `--save_state_filename=maps/map.pbstream` 建图；再在 launch 设 `--load_state_filename`，Lua：

```lua
TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }
```

`--load_frozen_state=true`。

---

## 命令行参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--localization_mode` | string，`cartographer` | 选后端：`cartographer` / `atlas` / `argus` | 写成别的名字时按未识别处理，行为退回默认 |
| `--configuration_directory` | string，`autonomy/localization/conf/cartographer` | Lua 目录，空值时用这个默认 | 指错目录时启动即失败 |
| `--configuration_basename` | string，`backpack_2d.lua` | 主配置文件名 | 同上 |
| `--start_trajectory_with_default_topics` | bool，true | 第一帧自动建轨迹 | 关闭后录包回放不建轨迹，位姿没有输出 |
| `--load_state_filename` | string，空 | 加载 `.pbstream` | 写错路径时启动失败 |
| `--load_frozen_state` | bool，true | 载入后冻结轨迹 | 关掉后旧轨迹会被新观测改动 |
| `--save_state_filename` | string，空 | 退出时序列化 | 留空则不落盘，下次要重跑建图 |

前三项与后三项来源不同：`--localization_mode`、`--load_*`、`--save_*` 是 CLI11 定义的选项；
`--configuration_directory` 与 `--configuration_basename` 是 gflags，所以 launch 里也写成
`--flag=value` 的形式。

Atlas / Argus：[使用指南](../04_usage.md)。

---

## 配置

目录：`autonomy/localization/conf/cartographer/`（14 个 Lua，下面列常用的）

| 文件 | 用途 |
|------|------|
| `backpack_2d.lua` | 默认 2D（MultiEcho + 内嵌 grid） |
| `backpack_2d_with_grid.lua` | grid 配置从主配置里拆出来，供独立 grid 使用 |
| `backpack_2d_localization.lua` | 纯定位 |
| `robot_2d_ekf.lua` | 轮速 IMU 融合版，配 `autonomy.ekf` |
| `autosim_2d.lua` | Habitat 仿真输入 |
| `trajectory_builder_2d.lua` | 2D 前端 |
| `pose_graph.lua` | 回环 / 优化 |

`backpack_2d.lua` 的实际取值：

| 字段 | 值 | 后果 |
|------|-----|------|
| `map_frame` / `odom_frame` | `map` / `odom` | 与规划、控制约定的链路一致 |
| `tracking_frame` | `imu_link` | 改错会让位姿整体倾斜 |
| `provide_odom_frame` | `true` | 由定位自己发 `map→odom` |
| `num_multi_echo_laser_scans` | 1 | 单回波输入；多回波要改这里 |
| `multi_echo_laser_scan_topics` | `{ "/echoes_1" }` | 通道名带前导斜杠，写 `scan` 收不到数据 |
| `publish_occupancy_grid` | `true` | 没有 `/map` 时先查这一项 |
| `num_accumulated_range_data` | 10 | 攒 10 帧再匹配；调小更灵敏、更费算力 |

| 块 | 关键参数 |
|----|----------|
| `submaps` | `num_range_data`、`resolution` |
| `ceres_scan_matcher` | `occupied_space_weight` |
| `motion_filter` | `max_distance_meters` |
| `pose_graph` | `optimize_every_n_nodes`、`constraint_builder.min_score` |

静态 TF 例：`base_link`→`imu_link` / `horizontal_laser_link`（偏移约 0.1007, 0, 0.0558 m）。

---

## 算法：概率栅格、两段配准与位姿图

前端做三件事：把一帧激光变成若干去畸变的点，把它对到当前子图上，决定要不要写进子图。
后端只做一件事：把子图之间的约束放进位姿图一起优化。

**概率栅格。** 每个格子存占据概率，更新在 log-odds 域做加法：

$$
l \leftarrow l + \Delta, \qquad
\Delta_{\text{hit}} = \ln\frac{0.55}{0.45} \approx +0.2007, \qquad
\Delta_{\text{miss}} = \ln\frac{0.49}{0.51} \approx -0.0400
$$

读取时再还原成概率 $p = 1/(1+e^{-l})$。一次命中约等于五次未命中的权重（$0.2007/0.0400 \approx 5$），
所以一束激光扫过空地不会立刻把已经确认的墙抹掉；反过来，墙要连续被穿过多次才会淡出。

| 参数 | 类型与本仓库取值 | 作用 | 调错的后果 |
|---|---|---|---|
| `hit_probability` | double，0.55 | 命中增量，必须大于 0.5 | 小于 0.5 时命中反而降低占据概率 |
| `miss_probability` | double，0.49 | 穿过增量，必须小于 0.5 | 大于 0.5 时穿过会把墙「建」出来 |
| `insert_free_space` | bool，true | 是否把穿过的格子标为空闲 | 关掉后只有命中写入，走廊不会被清空 |
| `submaps.grid_options_2d.resolution` | double，0.05 m | 栅格边长 | 细化一倍，子图内存约涨四倍 |

**两段配准。** 位姿不是一步解出来的：

| 段 | 做什么 | 本仓库设置 |
|---|---|---|
| 初值 | 用上一帧位姿做常速度外推 | `pose_extrapolator.use_imu_based = false` |
| 可选粗配准 | 在搜索窗内做实时相关扫描匹配 | `use_online_correlative_scan_matching = false`，默认不走这一段 |
| 精配准 | Ceres 最小化栅格代价与先验偏差 | 见下式 |

Ceres 的代价函数是三项之和：

$$
E(T) = w_o \sum_i \big(1 - M(T p_i)\big)^2 + w_t \lVert t - t_0 \rVert^2 + w_r \lVert \theta - \theta_0 \rVert^2
$$

$M$ 是概率栅格的双三次插值，$p_i$ 是去畸变后的点，$t_0,\theta_0$ 是外推初值。权重取
$w_o = 1$、$w_t = 10$、$w_r = 40$，即更不愿意偏离初值、尤其不愿意转向；求解 20 次迭代、单线程。

$w_r$ 远大于 $w_t$ 是有原因的：角度偏差在远处会放大成很大的点位偏差，而旋转权重只作用在一维角度上。
这就是「轨迹整体旋转了几度」比「平移偏了几厘米」更少见的原因。

**运动滤波。** 匹配成功后也不一定写子图，要满足下列任一条件：

| 条件 | 本仓库取值 |
|---|---|
| 距上次插入的时间 | 超过 5 s |
| 位移 | 超过 0.2 m |
| 转角 | 超过 1° |

三个都没到就跳过插入。所以在原地小幅调整时「地图好像没更新」是设计如此，不是故障。

**子图与位姿图。** 每个子图收满 `num_range_data`（90）个 range data 就封口；子图间约束由
`constraint_builder` 用分支定界在搜索窗内搜索，命中后加入位姿图，按 `optimize_every_n_nodes`
在后台优化。回环也是这一套：没有单独的「回环检测器」，而是子图间约束的一种。

**多回波与去畸变。** 输入是多回波 `/echoes_1`，每帧切 10 段（`num_subdivisions_per_laser_scan`），
每段用该时刻的位姿去畸变；再按 `num_accumulated_range_data = 10` 攒 10 帧做一次匹配。
以 10 Hz 激光为例，一帧匹配用到的点来自约 1 秒的观测，这是它抗噪的原因，也是它响应偏慢的原因。

距离方向还有两道过滤：`min_range = 0`、`max_range = 30` 米。前者意味着不做最小距离剔除，近处回波（包括可能的车体自反射）都会进匹配；后者把 30 米外的点丢掉，室外远距离场景要按传感器改。高度方向 `min_z = -0.8`、`max_z = 2.0` 米，超出这个高度带的点不参与建图——单线激光的 z 恒为 0，不受影响，多线雷达装在坡道上时要注意这一条。

## 数据流

1. 订阅：`/echoes_1`（多回波）、`/imu`、`/tf`；`use_odometry = false`，不订阅轮速。
2. 切分：一帧按 `num_subdivisions_per_laser_scan` 切成 10 段，每段取对应时刻的位姿做运动补偿。
3. 累积：攒够 `num_accumulated_range_data` 段后合成一次 range data。
4. 滤波：固定体素 0.025 m；点太多时改用自适应体素（目标 0.5 m，最少 200 点）。
5. 初值：位姿外推器给出预测位姿。
6. 精配准：Ceres 在概率栅格上解出本帧位姿。
7. 插入判定：运动滤波三条件任一成立才写入子图，栅格按 log-odds 增量更新。
8. 封口：子图满 90 个 range data 后转交后端。
9. 后端：子图间约束搜索 + 位姿图优化，回环与多子图融合都在这里。
10. 输出：`/tracked_pose` 20 ms 一次、`/submap_list` 300 ms 一次、`/map` 1 Hz（0.05 m）、
    `map→odom` 由节点发布。

---

## 通道与服务

**订阅**：`scan` / `echoes_*` / `points2` / `imu` / `odom` / `tf`（按 Lua 开关）。

**发布**：`map`、`submap_list`、`tracked_pose`、`tf`（`map→odom`）。

**服务**：`submap_query`、`start_trajectory`、`finish_trajectory`、`write_state`。

---

## 地图持久化

```bash
# 运行结束写 pbstream（launch 里已带这一项）
autonomy.localization --localization_mode=cartographer \
  --configuration_basename=backpack_2d.lua \
  --save_state_filename=data/maps/cartographer.pbstream
```

写盘发生在退出时，所以进程必须干净退出（`autolink launch stop`，别 `kill -9`）。中途要
落盘，用服务 `write_state`。

PGM 导出这条链现在断在构建上：写 PGM 的代码只有 `cartographer/node/map_io.cpp` 与
`pbstream_to_map_main.cpp` 里的 `Run()`，而后者没有对应的 `autocmake_binary`。要用就把
`pbstream_to_map_main.cpp` 加成一个目标，参数是 `pbstream_filename`、`map_filestem`、`resolution`。
纯定位与回放都不需要 PGM，直接用 `.pbstream`。

---

## 源码要点

`cartographer/node/`：`cartographer_node`、`map_builder_bridge`、`sensor_bridge`、`occupancy_grid_node`、`pbstream_to_map_main`。引擎：`mapping/{2d,3d}`、`io/`、`common/`。

---

## 调参与排错

| 现象 | 处理 |
|------|------|
| 漂移 / 模糊 | 查 IMU 外参；调 `ceres_scan_matcher` 权重 |
| 回环慢 | 减小 `optimize_every_n_nodes` |
| 实时性差 | 增大 `motion_filter`；减小 `num_accumulated_range_data` |
| 无 `/map` | `publish_occupancy_grid` 或启动 occupancy_grid 节点 |
| 无激光 | backpack 需 `echoes_1`，非 `scan` |
| TF 超时 | 检查 `*_static_transform.yaml` |
| 纯定位跳变 | 同一机器人配置 + pbstream |

---

## 与 cartographer_ros

| 项 | autonomy |
|----|----------|
| 中间件 | autolink + `commsgs` |
| 配置 | 同 Lua 语义，目录见上 |
| 启动 | `autolink launch` |
| 数据 | `rosbag` → `.record` |

官方：[Cartographer 文档](https://google-cartographer.readthedocs.io/)。

## 小结

Cartographer 在仓库里有两条链路：在线建图（`localization_cartographer.launch`，`echoes_1` 加 IMU
进 `backpack_2d.lua`）与纯定位（加载冻结 `.pbstream` 并在 Lua 里配 `pure_localization_trimmer`）。
二进制只有 `autonomy.localization`；独立 grid 节点与 `.pbstream` 转 PGM 的 CLI 在当前构建里没有
产出，导出 PGM 需要自己加一个构建目标。

## 延伸阅读

- 纯 LIO 的另一条路：[Argus 激光–惯性 Voxel-SLAM](../06_argus.md)
- 视觉后端：[Atlas 视觉 / VIO SLAM](../08_atlas/guide.md)
- 后端怎么装配：[定位架构](../05_architecture.md)
