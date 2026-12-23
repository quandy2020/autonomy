# 配置说明

autoviz 用预设文件描述布局：有哪些显示项、各自订阅哪条通道、用什么颜色与尺寸。本页说明
预设的结构与修改方式。

## 预设文件

默认行为：不带 `--config` 启动时读 `default.autoviz`，仓库另有 10 份按场景准备的预设。一份预设由
三层组成，别把三层混成一层。

![三层结构：面板段、相机与 Displays 列表；右表是十一份预设各自的显示项数量](images/fig_autoviz_config.png)

| 层 | 顶层键 | 作用 |
|---|---|---|
| 面板 | `ChannelGraphPanels`、`ChannelsBrowser`、`ImagePanels`、`PlotPanels` | 停靠面板的默认状态 |
| 面板 | `PublishPanels`、`RawMessages`、`TeleopPanels`、`TfTreePanels` | 发布、原始消息、遥控与 TF 树 |
| 场景 | `Displays`、`CurrentView`、`Views` | 3D 显示项列表、相机与命名视图 |
| 外壳 | `Global`、`Window`、`Toolbar`、`Tools` | 全局设置、窗口布局与工具栏 |

十一份预设的 3D 显示项数量差别很大，这是选预设时最直观的指标：

| 文件 | 面向 | 3D 显示项 |
|---|---|---|
| `default.autoviz` | 通用 | 14 |
| `navigation.autoviz` | 导航调车 | 22 |
| `cartographer.autoviz` | 建图 | 6 |
| `atlas.autoviz` | 视觉 SLAM | 11 |
| `argus.autoviz` | 激光惯性 | 10 |
| `argus_avia.autoviz` | Voxel-SLAM（Avia） | 10 |
| `argus_mid360.autoviz` | Voxel-SLAM（Mid-360） | 9 |
| `argus_traj.autoviz` | Argus 轨迹对照 | 3 |
| `far_planner.autoviz` | 探索 | 7 |
| `manip.autoviz` | 机械臂抓取 | 16 |
| `radar.autoviz` | 雷达 | 6 |

各份预设各有侧重：`far_planner` 带可见性图与全局代价地图，`radar` 用俯视正交相机加雷达视野框，
`manip` 面向机械臂抓取（含腕部点云与检测框），`argus_avia` / `argus_mid360` 对应 Voxel-SLAM 回放。

## 预设包含什么

`Displays` 是一个列表，每个条目描述一个显示项：

| 字段 | 含义 | 缺失或写错的后果 |
|---|---|---|
| `Name` | 显示项名，可重复 | 面板里显示为空白名，难区分 |
| `Type` | 显示类型，如 `PointCloud2`、`Path`、`Map` | 写成未知类型时该条目不加载 |
| `Channel` | 订阅的通道，空串表示不订阅 | 为空时只画静态元素，如 `Grid` |
| `Enabled` | 是否启用 | 关掉后保留配置但不绘制 |
| `Properties` | 颜色、线宽、`reference_frame` 等 | 少写时用该类型的缺省值 |

`default.autoviz` 里的机器人模型条目就是这样写的：

```yaml
Displays:
  - Name: RobotModel
    Type: RobotModel
    Channel: /joint_states
    Enabled: true
    Properties:
      description_channel: /robot_description
      description_source: Topic
      alpha: 1.0
CurrentView:
  Type: Orbit
  Distance: 25.8
  Pitch: 1.37
  Yaw: -3.095
```

`CurrentView` 存相机：`Type` 选 `Orbit` 或 `FPS`，`Distance`、`Pitch`、`Yaw`、`Target` 决定视角。
`FocalShapeSize` 是固定尺寸（0.05 m 一类），不随距离缩放。

## 参数

启动参数决定「加载哪份预设、开哪些服务」。默认值直接取自 `autoviz/main.cpp` 的
`QCommandLineOption`，不是本页约定。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-c, --config FILE` | 路径，缺省空 | 加载 `.autoviz` 预设 | 文件不存在时静默跳过，得到空布局 |
| `-s, --splash-screen PATH` | 路径，缺省内置启动图 | 替换启动画面 | 传空字符串即禁用启动图 |
| `--no-ws` | 开关，缺省关 | 关闭内嵌 WebSocket 服务 | 远端面板与浏览器端连不上 |
| `--ws-host HOST` | 地址，`127.0.0.1` | WebSocket 绑定地址 | 设 `0.0.0.0` 等于把面板暴露到局域网 |
| `--ws-port PORT` | 端口，`8765`；`0` 表示关闭 | WebSocket 端口 | 越界或非数字被忽略，仍用默认端口 |
| `--bridge-url URL` | `ws://` 或 `wss://`，路径必须是 `/` | 连远端 autolink Bridge | 带查询串或子路径时以退出码 2 结束 |
| `--bridge-token-file FILE` | 文件路径 | 从文件读 Bearer token | 非 WSS 且非回环地址时退出码 2 |
| `--bridge-latest-topic TOPIC` | 话题名，可重复 | 远端话题只保留最新样本 | 未同时给 `--bridge-url` 时退出码 2 |

位置参数按后缀分流，这条规则没有开关可关：

| 后缀 | 处理 |
|---|---|
| `.autoviz`、`.yaml`、`.rviz` | 当作预设，等价于 `--config` |
| `.record`、`.bag`、`.mcap` | 当作录制文件，打开并回放 |
| 其他 | 报错退出 |

不带 `--config` 时，程序按**可执行文件所在目录**依次找 `default.autoviz` 与
`config/default.autoviz`，候选根包括 `app_dir`、上一级、上两级、`../share/autonomy/autoviz`、
`../share/autoviz`、`../../share/autonomy/autoviz`、`../../../src/autonomy/autoviz`，全找不到才回退
相对路径 `config/default.autoviz`。所以「换目录启动就丢了默认布局」不是配置写错，而是搜索根不覆盖
当前布局；显式传 `--config` 可以绕开这套推断。

## 修改预设

| 步骤 | 操作 | 判据 |
|---|---|---|
| 1 | 复制一份预设并改名 | 共享文件不被改动 |
| 2 | 在 `Displays` 下追加或修改条目 | 每项都有 `Name`、`Type` |
| 3 | 调 `CurrentView` 与面板段 | 打开后视角与面板符合预期 |
| 4 | 启动时用 `--config` 指向副本 | 面板里出现新显示项 |

第二步是唯一会改变「画什么」的动作；第一、三步只改「从哪看、面板怎么摆」。直接改
`default.autoviz` 会在下次拉取时冲突，也会把仓库默认布局改掉。

## 通道绑定

| 字段 | 作用 | 常见错误 |
|---|---|---|
| `Channel` | 订阅哪条通道 | 分层名少写一层，如 `detections` 与 `base/detections` |
| `Type` | 决定解析方式与画法 | 用 `Path` 去画点云，帧率骤降且看不出结构 |
| `Properties.reference_frame` | 在哪个帧里绘制 | 引用不存在的帧时整项不动 |
| `Enabled` | 临时关掉一项 | 关掉后仍占面板一项，容易误判「没数据」 |

消息类型不在预设里单独声明：它由 `Type` 隐含，`Type` 与通道实际类型不符时该项不显示。
## 视图与坐标系

| 项 | 影响 |
|---|---|
| 固定帧 | 场景原点与跟随目标 |
| 相机视角 | 观察角度与距离 |
| 网格间距 | 空间尺度感 |

第一项决定「相机跟谁走」：设成地图帧时视角固定，设成基座帧时随机器人移动。

## 性能相关配置

| 配置 | 影响 |
|---|---|
| 点云采样 | 帧率与细节 |
| 保留时长 | 内存与拖尾 |
| 绘制频率 | 渲染负担 |

三者是调优的主要入口，其余配置对性能影响很小。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 显示项空白 | 通道名或类型不符 | 用命令行核对 |
| 位置错位 | 坐标系不存在 | 检查变换发布 |
| 启动慢 | 预设包含过多显示项 | 精简预设 |
| 更新后配置丢失 | 改了共享文件被覆盖 | 复制成自己的预设 |

## 小结

预设是「布局与绑定」的集合。修改遵循三条纪律：复制、只绑存在的通道、只引用存在的
坐标系。

## 延伸阅读

- 数据类型：[显示数据类型](03_data_types.md)
- 工具对照：[概览](01_overview.md)
- autoviz 实现： [autoviz](08_autoviz.md)

接下来读：[架构设计](05_architecture.md)。
