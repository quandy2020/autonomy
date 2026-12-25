# 可视化概览

三种可视化工具的能力边界、数据来源与同通道系统的关系，决定了「看什么该用哪个」。

## 能力对照

| 能力 | autoviz | Foxglove | RViz2 |
|---|---|---|---|
| 直连本栈通道 | 支持 | 经桥接 | 需转换 |
| 3D 场景 | 支持 | 支持 | 支持 |
| 自定义面板 | 支持 | 有限 | 插件形式 |
| 远程访问 | 需自建 | 原生支持 | 不支持 |
| 依赖 | Qt 与图形栈 | 浏览器 | ROS 2 |

第一行是核心差异：只有 autoviz 直接消费通道，其余两者都需要转换层。

## 数据流：数据来源

![同一条通道，四条到达屏幕的路径](images/fig_viz_paths.png)

四条路径的共同起点都是 autolink 通道，差别全在「通道之后」：只有 autoviz 直连不转换，其余三条
各多一层。最后一条（RViz2）要同时换传输、消息与坐标系，所以它只在已经引入 ROS 2 时才值得。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  CH["autolink 通道"] --> AV["autoviz：直连"]
  CH --> WS["autoviz WS 服务器：自有帧格式"]
  WS --> RC["远程客户端"]
  CH --> BR["桥接"]
  BR --> FG["Foxglove：另写转换"]
  CH --> CV["自写转换器"]
  CV --> RV["RViz2：ROS IDL"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class BR,CV process
  class CH,AV,WS,RC,FG,RV external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

三条转换路径都会引入延迟与额外进程，因此它们适合「看」，不适合「测」。前两条的转换器仓库里没有现成实现，
要自己写；第三条尤其要注意，RTPS 上的 `UnderlayMessage` 不是 ROS 消息，转发字节没有用。第二行的内嵌
服务器是 autoviz 自己的通道转发，不是 Foxglove 服务端：帧格式与 `schema` 编码都不同，
接 Foxglove 客户端需要一层适配。

## autoviz 的组成

| 模块 | 职责 |
|---|---|
| 插件与显示项 | 订阅通道并绘制 |
| 渲染 | 场景图与 OpenGL |
| 界面 | 面板、菜单、配置 |
| 变换 | 坐标系查询 |
| 桥接 | 与通道系统对接 |

五个模块中，显示项数量最多，也最常被扩展。

## 显示项规模

autoviz 的显示项按数据类型组织，覆盖位姿、几何、地图、语义、状态五类，总量在数十个
量级。新增数据类型时通常需要新增对应的显示项。

## 配置预设

仓库提供多份预设，对应不同任务：

| 预设 | 用途 |
|---|---|
| `default` | 通用布局 |
| `navigation` | 导航调车 |
| `cartographer` | 建图 |
| `atlas` | 视觉 SLAM |
| `argus` | 激光惯性 |
| `argus_avia` | Voxel-SLAM（Avia） |
| `argus_mid360` | Voxel-SLAM（Mid-360） |
| `argus_traj` | 轨迹对照 |
| `far_planner` | 探索 |
| `manip` | 机械臂抓取 |
| `radar` | 雷达 |

预设是布局与显示项的组合，切换预设等于切换「看什么」。

## 与命令行分工

| 任务 | 命令行 | 可视化 |
|---|---|---|
| 有没有数据 | 是 | 否 |
| 频率对不对 | 是 | 否 |
| 几何对不对 | 否 | 是 |
| 语义对不对 | 否 | 是 |

前两行用 `autolink channel` 系列命令，后两行才需要打开界面。

## 小结

三种工具的能力差异在「是否直连通道」。autoviz 直连，是主力；其余两者经桥接，适合补充。
显示项与预设决定看到什么。

## 延伸阅读

- 快速上手：[快速开始](02_quickstart.md)
- 显示项与数据：[数据类型](03_data_types.md)
- autoviz 实现： [autoviz](08_autoviz.md)
