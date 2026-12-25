# autoviz 使用

autoviz 是本栈的主力可视化工具：纯 C++、Qt 6 界面、Ogre 渲染，直接订阅 autolink 通道，
不需要 ROS。本页说明它的显示模型、插件机制、环境变量与日常用法。

## 问题与适用场景

可视化工具要在三种情况下都不崩：数据快于渲染、数据时有时无、没有显卡。前者要求丢帧而不是
排队，中者要求显示项能优雅降级，后者要求能退到软件渲染。这三点决定了 autoviz 的显示模型。

| 场景 | 结论 | 理由 |
|---|---|---|
| 调车、看代价地图与路径 | 首选 | 预设 `navigation` 直接可用 |
| 建图过程观察 | 用预设 `cartographer` | 栅格、扫描、子图同屏 |
| 服务器或无 GPU 环境 | 用 `AUTOVIZ_SOFTWARE_GL=1` | 退到软件 OpenGL |
| 自动化冒烟测试 | 用 `AUTOVIZ_SMOKE_SPLIT_MS` | 布局稳定后自动分屏 |
| 需要 RViz 插件生态 | 不适用 | 插件 ABI 与 RViz 不同 |

## 显示模型

一个显示项就是「一条通道 + 一个绘制器」。数据到达时进入队列，绘制发生在 UI 线程：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[autolink 通道] --> B[Reader 回调 → MessageQueue]
  B --> C{onUpdate：UI 线程}
  C -->|取最新一帧| D[onDraw → SceneOverlay]
  C -->|无新数据| E[保持上一帧画面]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D process
  class E data
  class C decision
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

这条链上有两个关键约束：回调只入队，不做解析；绘制只取最新，不追历史。前者保证网络或订阅
线程不被渲染拖慢，后者保证画面永远不是「越画越落后」。

队列默认深度是 1，也就是只保留最新一帧。深度改成大于 1 后变成先进先出，超出上限时丢最旧的
一帧。两种策略的差别在 UI 卡顿时才会显现：

![队列深度为 1 时的丢帧时序：s133 被覆盖，s200 才被画出](images/fig_autoviz_queue.png)

一次 120 ms 的长帧期间到达 `s133` 与 `s200`。深度为 1 时 `s133` 被覆盖，260 ms 处直接画
`s200`，画面始终对应最新世界；深度为 3 时三帧都会被画出来，但 `s133` 晚了 127 ms 才显示，
画面在追过去的时刻。调车看实时性，用默认的 1；做逐帧回放，才调大。

## 插件机制

显示项编译成独立 `.so`，通过一个 C 符号注册，注册表在运行时装配：

| 项 | 约定 |
|---|---|
| 导出符号 | `autoviz_register_displays`（宏 `AUTOVIZ_DISPLAY_PLUGIN_EXPORT`） |
| 注册调用 | `RegisterDisplayPlugin(registry, type, creator, default_config)` |
| 类型标识 | 字符串 `typeId()`，与配置里的 `type` 对应 |
| 通道绑定 | `channel()` / `setChannel()` |
| 生命周期 | `onEnable` 订阅、`onDisable` 退订 |
| 每帧回调 | `onUpdate()` 取队列、`onDraw(SceneOverlay&)` 提交几何 |
| 持久化 | `load(config)` / `save(config)`，显示项状态随预设保存 |

大多数字段型显示项继承 `ChannelDisplay<ProtoT>`：模板负责订阅、解码、状态提示与取最新帧，
子类只实现 `processMessage`。`plugins/displays/` 下已有 44 个带实现的显示项目录（46 个目录减去
`common`、`util` 两个公共件），
覆盖激光、点云、代价地图、TF、机器人模型、雷达、音频等。

数组型数据（如点云）的解析成本最高，`onUpdate` 里只保留最新一帧，正是为了避免解析积压——
排队会让内存和延迟同时上升，而旧帧对调车没有价值。

## 预设

`config/` 下有 11 套预设，`--config` 指向其中一个：

| 预设 | 面向 | 关键显示项 |
|---|---|---|
| `default.autoviz` | 通用 | 点云、路径、里程计、地图、机器人模型、TF |
| `navigation.autoviz` | 调车 | 路径、MarkerArray、点云、地图、机器人模型 |
| `cartographer.autoviz` | 2D 建图 | 占据栅格、激光扫描、位姿、路径、TF |
| `atlas.autoviz` | 视觉 SLAM | 整体点云、地图点、稠密图、占据栅格、估计/优化/真值三条轨迹 |
| `argus.autoviz` | 激光惯性 | 激光扫描、配准点云、地图点云、轨迹、真值与估计里程计 |
| `argus_avia.autoviz` | Voxel-SLAM（Avia） | 当前扫描、当前路径、点云地图、TF |
| `argus_mid360.autoviz` | Voxel-SLAM（Mid-360） | 当前扫描、当前路径、点云地图、TF |
| `argus_traj.autoviz` | 轨迹评估 | 估计轨迹与真值轨迹两条 Path，加一层 Grid |
| `manip.autoviz` | 机械臂抓取 | 机器人模型、规划/执行轨迹、夹爪位姿、检测框、腕部点云 |
| `far_planner.autoviz` | 探索 | 整体地图、深度点云、全局代价地图、可见性图、路径、里程计 |
| `radar.autoviz` | 雷达 | 雷达视野框、雷达扫描、航迹、原始点云、坐标轴与网格 |

`radar.autoviz` 用了一组雷达专用显示类型（`RadarFov`、`RadarScan`、`RadarTracks`），并把相机设成
`TopDownOrtho`：俯视正交，距离按米标定，才看得清 ±43° 视场内的回波分布。

预设是纯文本配置，复制一份改通道即可得到自己的布局；面板布局、相机视角、显示项开关都会
随预设保存。

## 环境变量

| 变量 | 作用 | 什么时候用 |
|---|---|---|
| `AUTOVIZ_SOFTWARE_GL` | 强制软件 OpenGL（也接受 `LIBGL_ALWAYS_SOFTWARE`） | 容器、无 GPU 主机、虚拟机 |
| `AUTOVIZ_PLUGIN_PATH` | 额外的插件搜索路径，冒号分隔 | 插件不在安装目录时 |
| `AUTOVIZ_RESOURCE_PATH` | 资源（网格、材质）搜索路径 | 自定义资源目录 |
| `AUTOVIZ_OGRE_PLUGIN_DIR` | Ogre 渲染插件目录 | 自行编译 Ogre 时 |
| `AUTOVIZ_COVERAGE_TAB` | 启动时打开覆盖率页签 | 路径覆盖调试 |
| `AUTOVIZ_SMOKE_SPLIT_MS` | 布局稳定 N 毫秒后自动左右分屏 | 截图与冒烟测试 |
| `AUTOVIZ_OGRE_LOG_INFO` / `_WARNING` / `_ERROR` | 打开对应级别的 Ogre 日志 | 排查渲染初始化失败 |

`AUTOVIZ_SOFTWARE_GL` 的判定是双向的：显式置 1 强制软件渲染，显式置 0 强制硬件渲染，
不设置时按平台默认。容器里没设这个变量、又拿不到 GPU 上下文，是最常见的「启动即崩」。

## 使用指南

```bash
export PATH="$PWD/build/release/bin:$PATH"
autoviz --config autoviz/config/navigation.autoviz
```

无显示器或容器环境：

```bash
export AUTOVIZ_SOFTWARE_GL=1
export QT_QPA_PLATFORM=offscreen   # 仅截图/冒烟时使用
autoviz --config autoviz/config/default.autoviz
```

日常操作里最影响效率的是固定帧：

| 目的 | 固定帧设为 | 效果 |
|---|---|---|
| 看全局地图 | `map` | 视角不随机器人移动 |
| 跟随机器人 | `base_link` | 视角锁定车体 |
| 看传感器局部 | 对应传感器帧 | 观察扫描与点云的原始形态 |

加显示项时先确认通道有数据，再调显示参数。`autolink channel info <name>` 能直接看出该通道
是否有发布者，比在界面上反复试要快。

## 性能

| 措施 | 效果 | 代价 |
|---|---|---|
| 点云降采样 | 帧率明显提升 | 细节丢失 |
| 关闭不看的显示项 | 减少解析与绘制 | 无 |
| 降低队列深度到 1 | 内存与延迟恒定 | 会丢中间帧 |
| 缩短轨迹保留时长 | 降低内存 | 看不到长历史 |

前三项里只有第一项会影响判断依据，后两项只影响「看到多少」，不影响「看到的是不是最新」。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即退出，日志提到 GL 上下文 | 无 GPU 且未开软件渲染 | `AUTOVIZ_SOFTWARE_GL=1` |
| 显示项列表里没有某类型 | 插件未加载 | 检查 `AUTOVIZ_PLUGIN_PATH` 与 `.so` 是否存在 |
| 显示项显示「无数据」 | 通道名不对或无发布者 | `autolink channel info` 核对 |
| 模型飘在半空或穿地 | TF 链缺段 | 检查 `map → odom → base_link` 是否完整 |
| 帧率随运行时间下降 | 队列深度大于 1 且解析慢 | 改回 1，或关闭点云显示项 |
| 画面卡在旧数据 | 上游停发 | 看通道 `hz`，不是界面问题 |

## 小结

autoviz 的显示模型只有两条规则：回调只入队、绘制只取最新。插件通过一个固定 C 符号注册，
通道绑定与生命周期由基类处理。环境变量里最要紧的是软件渲染开关，它决定了能不能在没有 GPU
的机器上打开。

## 延伸阅读

- 整体架构：[架构](05_architecture.md)
- 配置文件字段：[配置说明](04_configuration.md)
- 支持的消息类型：[显示数据类型](03_data_types.md)
- 与 RViz 的差异：[RViz2 对照](07_rviz2_ros2.md)

接下来读：[可视化综述](09_survey.md)。
