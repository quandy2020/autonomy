# 使用指南

定位的配置分两类文件：Lua 管算法参数，YAML 管外参与融合。下面按「文件在哪、常改哪几个键、
改错会怎样」展开。

## 配置文件地图

![十四份配置分成入口、调参、标定三层](images/fig_loc_configs.png)

三层各自回答一个问题：入口层决定跑哪种模式，调参层决定算法偏好，标定层记录量出来的数。底下三组
把常改的六项按问题归类——调参前先确定属于哪一类，否则会同时改动互相影响的量。

| 文件 | 作用 | 何时改 |
|---|---|---|
| `autosim_2d.lua` | 仿真 2D 场景 | 跑仿真 |
| `backpack_2d.lua` | 真实 2D 建图 | 上车建图 |
| `backpack_2d_localization.lua` | 纯定位 | 已有地图 |
| `robot_2d_ekf.lua` | 轮速与惯性融合 | 有里程计与 IMU |
| `trajectory_builder_2d.lua` | 局部建图参数 | 调匹配与子图 |
| `trajectory_builder_3d.lua` | 3D 建图参数 | 三维场景 |
| `pose_graph.lua` | 全局优化参数 | 调回环 |
| `map_builder.lua` | 后端总体参数 | 选择 2D 或 3D |
| `*_static_transform.yaml` | 传感器外参 | 换安装位置 |
| `wheel_imu_ekf.yaml` | 融合参数 | 调噪声与门限 |

前三行是入口，中间四行是常用调参，最后两行是标定结果。日常改动多集中在中间四行与最后
两行。

## 常改的六个键

| 键 | 缺省 | 作用 | 调大后 |
|---|---|---|---|
| `TRAJECTORY_BUILDER_2D.submaps.num_range_data` | 90 帧 | 一个子图包含多少帧 | 一致性更好，回环更粗 |
| `TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight` | 10 | 平移约束强度 | 平移更稳，旋转可能漂 |
| `TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight` | 40 | 旋转约束强度 | 旋转更稳，长走廊更易漂 |
| `TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters` | 0.2 m | 位移超过它才做匹配 | 省算力，快速运动易丢帧 |
| `POSE_GRAPH.constraint_builder.max_constraint_distance` | 15 m | 回环搜索半径 | 回环更多，误匹配风险上升 |
| `POSE_GRAPH.optimize_every_n_nodes` | 90（纯定位 35） | 每多少个节点做一次全局优化 | 省算力，漂移累积 |

前五个键在 `conf/cartographer/trajectory_builder_2d.lua`、`pose_graph.lua` 与 `autosim_2d.lua` 里；
`optimize_every_n_nodes` 在建图预设取 90、纯定位预设取 35。角度阈值 `max_angle_radians` 与位移并列，
缺省 `math.rad(1.)`，改它同样会改变跳帧频率。

六个键对应三类问题：局部匹配、回环、算力。调参前先确定属于哪一类，否则会同时改动互相
影响的量。

## 外参

静态变换写在 YAML 里，描述传感器相对基座的安装位姿：

| 字段 | 含义 | 常见错误 |
|---|---|---|
| 父坐标系 | 挂载基准 | 写成世界坐标系 |
| 子坐标系 | 传感器帧名 | 与驱动发布的帧名不一致 |
| 平移 | 三轴偏移，米 | 正负号反向 |
| 旋转 | 四元数或欧拉角 | 单位混用（度与弧度） |

第三条最隐蔽：偏移量取反后，建图仍然收敛，但整张地图会相对真实环境镜像偏移。判断方法
是把地图与卷尺测量的墙面距离对比。

## 建图与纯定位

| 任务 | 配置 | 额外参数 |
|---|---|---|
| 建图 | `backpack_2d.lua` | 保存状态文件路径 |
| 纯定位 | `backpack_2d_localization.lua` | 加载状态文件路径 |
| 融合建图 | 前者加 EKF 配置 | 里程计与 IMU 话题 |

纯定位要求初始位姿在地图范围内。初始位姿错误时，定位会收敛到错误位置且不再自行恢复，
表现为「位姿一直偏一个固定量」。

## 保存与恢复

| 操作 | 文件 | 说明 |
|---|---|---|
| 保存 | `.pbstream` | 建图结果，含子图与位姿图 |
| 加载 | 同上 | 纯定位的唯一输入 |
| 导出 | PGM 与 YAML | 供规划使用 |

导出后的栅格是规划的直接输入。分辨率与阈值在导出时决定，之后改规划参数无法纠正。

## 运行期观察

| 观察 | 命令 | 判据 |
|---|---|---|
| 频率 | `autolink channel hz <位姿通道>` | 与配置一致 |
| 数值 | `autolink channel echo <位姿通道>` | 静止稳定，运动平滑 |
| 变换 | `autolink node info <节点> -a` | 变换发布者存在 |

运动平滑的判据是相邻帧位姿差与速度匹配。若出现单帧大跳，先查时间戳，再查匹配初值。

## 调参顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["外参与时间同步"] --> B["局部匹配"]
  B --> C["子图规模"]
  C --> D["回环"]
  D --> E["全局优化"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,D,E process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

顺序不能颠倒：外参错时，任何算法调参都是在拟合错误模型。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 地图整体偏移 | 外参平移符号错 | 重新标定 |
| 地图镜像 | 旋转方向错 | 核对旋转约定 |
| 长走廊漂移 | 几何退化 | 加惯性或换后端 |
| 位姿抖动 | 时间戳不一致 | 统一时钟 |
| 回环误匹配 | 搜索半径过大 | 收紧半径，提高一致性门限 |
| 启动即中止，提示 `State file must be a .pbstream file.` | `--load_state_filename` 的后缀不对 | 改成 `.pbstream` |
| 启动即中止，提示 `Failed to open proto stream` | 路径不存在或不可读 | 先 `ls` 确认文件在哪 |

## 小结

使用定位要记住三件事：配置文件分 Lua 与 YAML 两类，常改六个键，调参顺序从外参开始。
外参错时先修外参，不要调算法。

## 延伸阅读

- 原理：[数学原理](03_math.md)
- 后端选择：[概览](01_overview.md)
- Cartographer 专题： [Cartographer](07_cartographer/guide.md)

接下来读：[定位架构](05_architecture.md)。
