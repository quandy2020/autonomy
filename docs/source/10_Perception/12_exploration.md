# 探索的感知侧

探索在仓库里是**已实现**的，代码在 `autonomy/task/exploration/`（约两万行），后端是 RGB-D 的
`rgbd_tare`。本页只讲感知与探索的交界：给它什么输入、它发什么话题、以及「谁真正发速度」。
探索会话与行为树本身见[多传感器探索](../17_Tasks/08_multisensor_exploration.md)。

![三条输入、一台 rgbd_tare、九条输出](images/fig_exploration_io.png)

左中右三段：深度与位姿进，地形与前沿出。最容易误判的是最后那条桥——探索**不直接发速度**。

## 数学原理

探索的感知侧只做两件可计算的事：把深度变成可通行地形，把「已知与未知的交界」变成候选观测点。

深度按针孔模型反投影到相机系，再经采集时刻位姿转到地图系：

$$
p_c=\left(\frac{(u-c_x)z}{f_x},\ \frac{(v-c_y)z}{f_y},\ z\right),\qquad
p_m=T_{\text{map,camera}}\,p_c
$$

投影点按体素聚合，落在同一体素的点数超过阈值才记为占据；低于阈值的稀疏点留作未知，而不是自由：

$$
\text{cell}(v)=\begin{cases}
\text{occupied} & n(v)\ge n_{\min}\\
\text{unknown} & n(v)<n_{\min}
\end{cases}
$$

候选观测点来自前沿：

$$
\mathcal{F}=\bigl\{c\in\text{free}\ \bigm|\ \exists\,c'\in N(c),\ \text{cell}(c')=\text{unknown}\bigr\}
$$

同一连通簇内的前沿按 $\le$ `frontier_cluster_tolerance_m` 合并成一个观测点。是否采纳还看归一化增益，
且表面与前沿用各自的阈值，互不借用：

$$
G=\frac{\text{新增覆盖点数}}{\text{参考点数}}\ge\tau_{\text{kind}}
$$

$\tau$ 就是 `minimum_incremental_surface_gain` 与 `minimum_incremental_frontier_gain`。两个阈值独立，
是为了避免「墙面容易涨点」把前沿任务挤掉。

## 预设：`perception_exploration.pb.txt`

:::{warning}
**这份预设的探索字段当前没有消费者。** `PerceptionOptions` 只有 `engine` 块被
`engine_component.cpp` 读取，`enable_rgbd_exploration`、`depth_topic`、
`planner_hz` 等在源码里没有 getter。原生 RGB-D 平台的入口是 YAML（`native_rgbd_platform.cpp`
读 `depth_topic` 与 `camera_info_topic`）加 `exploration_options_json`，改这份 .pb.txt
不会改变探索行为。
:::

`autonomy/task/exploration/conf/perception_exploration.pb.txt` 是探索专用的感知预设：

| 字段 | 值 | 含义 |
|---|---|---|
| `enabled` | true | 启用感知服务器 |
| `enable_rgbd_exploration` | true | 打开 RGB-D 探索 |
| `explorer_backend` | `rgbd_tare` | 后端名（字符串，不是枚举） |
| `odom_topic` | `/odom` | 里程计 |
| `depth_topic` | `/camera/depth/image_raw` | 深度图 |
| `camera_info_topic` | `/camera/depth/camera_info` | 内参 |
| `camera_frame` | `camera_depth_optical_frame` | 必须与 TF 里的名字一致 |
| `map_frame` | `map` | 世界系 |
| `planner_hz` | 2 | 规划频率 |
| `enable_exploration_nav_bridge` | true | 是否把观测点交给导航执行 |

同一份文件被 `system/conf/exploration.pb.txt` 引用，但引用不等于生效：该块没有读取点。启动原生平台要用 YAML 指定深度、内参与 `exploration_options_json`。

## 参数

下表只描述预设字段，当前都不生效；真正可调的输入在 YAML 与 `ExplorationOptions` 里。

| 参数 | 类型与取值 | 作用 | 调错的后果 |
|---|---|---|---|
| `enabled` | bool，true | 启用感知服务器 | 关掉后探索没有输入 |
| `enable_rgbd_exploration` | bool，true | 打开 RGB-D 探索 | 关掉只留点云路径 |
| `explorer_backend` | string，`rgbd_tare` | 后端名，不是枚举 | 写错启动即报未知后端 |
| `planner_hz` | int，2 | 规划频率 | 调高 CPU 上涨，调低观测点更新变慢 |
| `camera_frame` | string，`camera_depth_optical_frame` | 深度光学帧 | 与 TF 不一致时点云投不进地图 |
| `map_frame` | string，`map` | 世界系 | 与定位输出不一致时地形整体偏移 |
| `enable_exploration_nav_bridge` | bool，true | 观测点是否交给导航执行 | 关掉后只出点，不发速度 |
| `depth_topic` / `camera_info_topic` | string | 深度与内参通道 | 内参缺失时无法反投影 |

通道名都可在预设里改；改 `depth_topic` 不配套改 `camera_info_topic`，会得到「有图但没内参」的失败。

## 数据流与接口

输入是深度、内参与位姿，输出是地形、观测点与路径。下表是旧感知节点的默认话题名；原生平台的实际通道以配置为准。

| 话题 | 内容 | 谁消费 |
|---|---|---|
| `/exploration/waypoint` | 下一个观测点 | 导航（经桥） |
| `/exploration/path` | 跟随路径 | 可视化、调试 |
| `/exploration/global_path` | 全局段 | 控制器 |
| `/exploration/local_path` | 局部段 | 控制器 |
| `/exploration/map` | 探索地图 | 可视化、存档 |
| `/terrain_map` | 局部地形 | 可视化 |
| `/exploration/progress` | 进度 | 平台侧 |
| `/exploration/finished` | 完成信号 | 平台侧 |
| `/exploration/navigation_boundary` | 可航行边界 | 导航约束 |

九条里只有 `terrain_map` 不带 `/exploration/` 前缀——它是通用地形，不是探索专属。

## 六个阶段

探索会话按阶段推进（`ExplorationPhase`），每个阶段有独立的票号与状态：

| 阶段 | 含义 |
|---|---|
| `kStartupObservation` | 起步观测，建立初始地形 |
| `kSelect` | 选下一个观测点 |
| `kAdapt` | 把观测姿态调整到可执行 |
| `kObserve` | 到达并采集 |
| `kReturn` | 返回起点 |
| `kSave` | 保存地图 |

阶段结果不是简单的成功/失败，而是六态：`kPending`、`kSucceeded`、`kRetryable`、
`kInvalidated`、`kFailed`、`kCanceled`。后四种的区别在于「能不能重试」与「结论是否还成立」。

## 谁真正发速度

`enable_exploration_nav_bridge = true` 时，探索把观测点交给导航任务执行：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["探索会话"] -->|waypoint| B["导航任务：持槽"]
  B --> C["规划"]
  C --> D["控制"]
  D --> E["/cmd_vel"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

这条桥的后果是：探索与导航共用同一个互斥槽。探索跑着的时候，外部再下发导航会收到「忙」——不是
丢包，是被调度器挡住。反过来，探索被取消后迟到的子目标会被准入门丢弃。

## 与旧描述的差异

早前文档里写过「探索开关存在但后端未构建」，这不成立。核对结果：

| 曾写的内容 | 实际 |
|---|---|
| 开启后打印 `exploration backend is not built` | 全文搜不到这条日志 |
| 参数文件叫 `exploration_*.lua` | 仓库里没有这个文件；配置是 `.pb.txt` |
| 没有任何探索通道 | 九条通道列在上面 |
| 后端未构建 | `task/exploration/` 约两万行，含 15 个测试文件与 `integration/` 目录 |

## 使用指南

用探索预设启动，而不是默认感知栈：

```bash
autonomy.perception --conf=exploration.pb.txt
```

起来后按顺序验证四件事：

```bash
autolink channel hz /camera/depth/image_raw   # 深度有帧
autolink channel hz /odom                     # 位姿在更新
autolink channel hz /terrain_map              # 地形在产出
autolink channel echo /exploration/waypoint   # 有候选观测点
```

四条依次对应「有图、有位姿、有地形、有决策」。第三条为零而前两条正常，先查 `camera_frame` 与
`map_frame` 的坐标链；第四条为零而地形正常，查前沿阈值是否把候选全滤掉了。

最后确认速度来源：`enable_exploration_nav_bridge=true` 时 `/cmd_vel` 应由导航任务发出，而不是探索
模块。用 `autolink channel hz /cmd_vel` 配合任务日志看是谁在持槽。

## 失败模式

| 现象 | 先查 | 判据 |
|---|---|---|
| 开了开关但没话题 | 起的是哪份配置 | 必须是带 `enable_rgbd_exploration: true` 的那份 |
| 有 waypoint 但机器人不动 | `enable_exploration_nav_bridge` | 为 false 时只发布不执行 |
| 规划很慢 | `planner_hz` | 2 Hz 是设计值，调高不会更快 |
| 地形图错位 | `camera_frame` 与 TF | 名字不一致就用默认外参 |
| 探索与导航互相打断 | 互斥槽 | 两者共用，不能并行 |

## 失效条件

| 条件 | 后果 |
|---|---|
| `camera_frame` 与 TF 树不一致 | 地形整体偏移，无报错 |
| 深度图缺内参 | 无法反投影，地形为空 |
| 里程计时间戳滞后 | 地形拼接错位 |
| 桥关闭却期待它自己动 | 只发观测点，不发速度 |

## 小结

探索的感知侧是一份预设、三条输入、九条输出，后端是 `rgbd_tare`。它按六个阶段推进，状态有六种
而不止成功失败。速度永远由导航任务发，探索只给观测点。

## 延伸阅读

- 探索会话与十三步链路： [多传感器探索](../17_Tasks/08_multisensor_exploration.md)
- 原生 RGB-D 平台： [原生 RGB-D 平台](../17_Tasks/17_native_rgbd_platform.md)
- 任务互斥：[执行模式](../17_Tasks/06_execution_modes.md)

接下来读：[探索任务的多传感器观测入口](13_multisensor_observation.md)。
