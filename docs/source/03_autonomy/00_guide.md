# 核心栈指南

`autonomy/` 是同一份代码里的 12 个域。定位、地图、规划、控制、感知、预测各占一个子目录，共享框架层。

## 本章解决什么

| 你要做的事 | 进哪个域 |
|---|---|
| 改进程装配、配置读取、插件加载 | [Framework 框架核心](common/index.rst) |
| 位姿从哪来、漂了怎么查 | [Localization 定位](localization/index.rst) |
| 地图怎么建、图层怎么叠 | [Map 地图](map/index.rst) |
| 路径怎么搜出来、换规划器 | [Planning 规划](planning/index.rst) |
| 速度怎么算、控制器怎么换 | [Control 控制](control/index.rst) |
| 点云与图像怎么变成障碍 | [Perception 感知](perception/index.rst) |
| 行人下一步往哪走 | [Prediction 预测](prediction/index.rst) |
| 到点任务、行为树怎么编排 | [Tasks 导航任务](task/index.rst) |
| 与外部进程怎么对接 | [Bridge 通信桥接](bridge/index.rst) |
| 监控、急停、OTA | [System 系统域](system/index.rst) |
| 采集、回放、剖析工具 | [Tools 开发工具](tools/index.rst) |

## 阅读顺序

只查一件事，从上面那张表直接进域目录，不必按顺序读。要建立全景，按数据流走一遍：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["感知"] --> B["定位与地图"] --> C["预测"] --> D["规划"] --> E["控制"] --> F["任务编排"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D,E process
  class F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 域之间的三个约定

- **不跨域调用实现**：域之间只走通道与服务，头文件依赖仅允许指向 `common/`。
- **配置随域走**：每个域自己的参数在自己的 `config/`，不集中在一张总表。
- **失败要上报**：域内可恢复的异常降级，不可恢复的上报到系统域，不静默吞掉。

判断一段代码该放哪个域，只看它输出什么：输出位姿归定位，输出速度归控制，输出「做什么」归任务。

下一章：[通信层指南](../04_autolink/00_guide.md)。
