# 定位架构

定位是一个进程、三个后端、一套接口。后端在启动时选定，运行期不切换；切换后端等于换配置并
重启进程。本页说明后端如何被创建、各自的输入输出、以及变换为什么只发布一段。

## 问题与适用场景

同一个仓库里放三种 SLAM，不是为了让人选，而是因为输入模态不同：只有激光、只有相机、激光
加惯性，适用的场景完全不同。统一到一个进程里，下游（建图、规划、控制）只依赖同一套位姿与
变换，换传感器不必改下游。

| 输入模态 | 后端 | 典型场景 |
|---|---|---|
| 2D 激光，可选轮速 | Cartographer | 室内平地、扫地机、AGV |
| 3D 激光加惯性 | Argus | 园区、坡道、多层建筑 |
| 单目或双目相机，可选惯性 | Atlas | 无激光、成本敏感的平台 |

## 进程结构

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[localization_main] --> B[CLI 解析 + LocalizationOptions]
  B --> C[LocalizationServer]
  C --> D{CreateBackend}
  D -->|Cartographer| E[CartographerBackend]
  D -->|Atlas| F[AtlasBackend]
  D -->|Argus| G[ArgusBackend]
  E --> H[autolink 节点：位姿 / 变换 / 地图]
  F --> H
  G --> H

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,E,F,G process
  class D decision
  class H external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`LocalizationServer` 是一个门面：`Start()` 里调用 `CreateBackend()` 造出唯一一个后端，
把生命周期交给它；`Shutdown()` 时先让后端结束轨迹、跑完最终优化，再按需写状态文件。
重复调用 `Start()` 只打一条告警并返回成功，不会起第二个后端。

## 后端枚举与构建开关

| 名称 | 枚举值 | 字符串参数 | 编译条件 |
|---|---|---|---|
| Cartographer | 0 | `cartographer` | 始终可用 |
| Atlas | 2 | `atlas` | 始终可用 |
| Argus | 3 | `argus` | 需要 `AUTONOMY_HAS_ARGUS=1` |

缺号是历史原因，枚举值只在内部使用，命令行永远用字符串。选 `argus` 但构建时没有打开
该开关，`CreateBackend` 会打印 `Argus backend is not available in this build.` 并返回空指针，
随后 `Start()` 失败——不是静默回退到 Cartographer。

`autonomy/localization/msf/` 与 `autonomy/localization/rtk/` 目前是空目录（源码为 0 字节），
不在后端枚举里，也不参与构建。

## 后端选项

三个后端的选项都挂在同一个 `LocalizationOptions` 上，按前缀分组：

| 组 | 关键字段 | 默认值 | 说明 |
|---|---|---|---|
| Cartographer | `configuration_directory` / `configuration_basename` | `conf/cartographer` / `backpack_2d.lua` | 由 glog 风格参数传入 |
| Cartographer | `load_state_filename` / `load_frozen_state` | 空 / `true` | 纯定位时加载并冻结 |
| Cartographer | `save_state_filename` | 空 | 退出时写回 |
| Atlas | `atlas_config_path` / `atlas_vocabulary_path` | 空 | 两者都必须非空，否则拒绝启动 |
| Atlas | `atlas_sensor_mode` | `monocular` | 另有双目与 RGB-D 模式 |
| Atlas | `atlas_maximum_dense_map_points` | `3000000` | 稠密点云上限 |
| Argus | `argus_config_path` | `argus/config/voxel_slam_default.yaml` | 相对工作区解析 |
| Argus | `argus_imu_queue_depth` / `argus_cloud_queue_depth` | `2048` / `32` | 允许范围 `[1, 4096]` |

队列深度这一项有硬边界：超出 `[1, 4096]` 时 `Start()` 直接拒绝，而不是截断到边界值。
IMU 与点云的默认值差 64 倍，是因为 IMU 频率在百赫兹量级、点云在十赫兹量级，两者需要的缓冲
时长才相当。

## 数据流与接口

| 后端 | 输入通道 | 主要输出 |
|---|---|---|
| Cartographer | `/scan`、`/imu`、`/odom`（按 Lua 配置订阅） | `/map`、`map → odom`、子图与轨迹 |
| Atlas | `/image`、`/camera/right/image`、`/camera/depth/image`、`/imu` | `/atlas/odometry`、`/atlas/trajectory`、`/atlas/map_points`、`/atlas/occupancy_grid` |
| Argus | `/points`、`/imu`、`/image` | 位姿与点云地图 |

Atlas 的输出通道全部可改，包括 `atlas_odometry_topic`、`atlas_trajectory_topic`、
`atlas_optimized_trajectory_topic`、`atlas_map_points_topic`、`atlas_tracking_image_topic`、
`atlas_loop_closures_topic`。其中 `atlas_odometry_topic` 的注释写得很明确：它是估计出的相机
位姿，永远不作为真值输入。

## 变换为什么只发一段

![TF 三段链与各自的发布者：map→odom、odom→base、base→传感器](images/fig_tf_chain.png)

三段变换由三个域发布，任何一段都不该有两个来源：

| 边 | 发布者 | 频率特性 |
|---|---|---|
| `map → odom` | 定位 | 只在回环或重定位时跳变 |
| `odom → base_link` | 里程计融合（`wheel_imu_ekf`）或驱动 | 连续、无跳变 |
| `base_link → 传感器` | 静态 TF | 常量 |

定位只发第一段，这是局部与全局分离的标准做法：`odom` 系内的运动连续，`map` 系的修正集中在
一条边上。若定位同时发 `odom → base_link`，它会与里程计抢同一个子节点，表现是两个来源交替
写入、位姿来回跳。

Cartographer 后端还有一处实现细节：autolink 没有 latched 的 `/tf_static`，所以静态外参在
启动时发一次之后，还会用 200 ms 的定时器反复重发。这样即使 autoviz 或下游节点在定位之后启动，
也能拿到 `base_link → laser` 这类外参。

## 使用指南

三个后端用同一个可执行文件，靠 `--localization_mode` 选择：

```bash
# 2D 激光建图
./localization --localization_mode cartographer \\
  --configuration_basename backpack_2d.lua

# 加载已有 pbstream 做纯定位，冻结地图
./localization --localization_mode cartographer \\
  --configuration_basename backpack_2d_localization.lua \\
  --load_state_filename maps/site.pbstream --load_frozen_state true

# 视觉 SLAM
./localization --localization_mode atlas \\
  --atlas_config conf/atlas/orb_settings.yaml \\
  --atlas_vocabulary conf/atlas/orb_vocab.fbow \\
  --atlas_sensor stereo

# 3D 激光惯性
./localization --localization_mode argus \\
  --argus_config autonomy/localization/argus/config/voxel_slam_default.yaml
```

`--save_state_filename` 配合建图使用：进程退出时把地图写回文件，下次可直接加载。建图时
`load_frozen_state` 保持 `false`，纯定位时设为 `true`——冻结后位姿仍会更新，但地图不再被改写。

启动后按这个顺序确认：

```bash
autolink node info localization
autolink channel hz /map
autolink channel info /tf
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即报缺少配置 | Cartographer 的 `configuration_directory`/`basename` 为空 | 显式传 `--configuration_directory` 与 `--configuration_basename` |
| `Argus backend is not available in this build` | 未打开 `AUTONOMY_HAS_ARGUS` | 重新构建，或改用其他后端 |
| Atlas 拒绝启动 | `atlas_config` 或 `atlas_vocabulary` 为空 | 两者都传，词袋文件需与地图匹配 |
| Argus 拒绝启动 | 队列深度不在 `[1, 4096]` | 改回默认的 2048 / 32 |
| 位姿在两个值之间跳 | 有第二个节点也在发同一段 TF | 只保留一个发布者 |
| 传感器外参查不到 | 下游启动晚于静态 TF 发布 | 依赖 200 ms 重发；仍失败则查 YAML 是否存在 |
| 加载地图后仍被改写 | `load_frozen_state` 为 `false` | 纯定位场景设为 `true` |

## 小结

定位进程的结构是「一个门面、三个后端、一套输出」。后端的选择在编译期与启动期各有一道
关卡，变换只在 `map → odom` 这一条边上发布。理解了这两点，就能解释绝大多数位姿跳变与
外参缺失问题。

## 延伸阅读

- 里程计与陀螺如何融合出 `odom → base_link`：[里程计融合](09_odometry_fusion.md)
- 激光 SLAM 的数学：[数学原理](03_math.md)
- Cartographer 配置与建图：[Cartographer](07_cartographer/index.rst)
- Atlas 视觉 SLAM：[Atlas](08_atlas/index.rst)
- Argus 激光惯性：[Argus LIO](06_argus.md)
