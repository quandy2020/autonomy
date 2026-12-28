# 框架核心指南

框架核心是 `autonomy/common` 与各域共用的装配方式：解析命令行、找配置、起变换、加载插件、把算法包成服务器。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看框架分几层 | [框架概览](01_overview.md) |
| 起一个最小进程 | [框架核心快速开始](02_quickstart.md) |
| 看域进程启动做了什么 | [框架架构](03_architecture.md) |
| 查配置从哪个文件读 | [配置管线](04_configuration.md) |
| 看服务器怎么持有插件 | [模块 Server](05_module_servers.md) |
| 换算法、查插件名 | [插件系统](06_plugin_system.md) |
| 看传感器、载具、音频边界 | [传感器、载具与语音](07_sensor_vehicle_audio.md) |
| 配坐标变换 | [坐标变换（transform 域）](08_transform.md) |
| 复用样条、SE(3)、估计器 | [共享数学与估计库](09_shared_math.md) |
| 查观测丢帧记账 | [观测契约：只读视图与损失记账](10_observation_contract.md) |
| 做几何安全判定 | [几何安全与目标适配](11_geometry_safety.md) |
| 查哪段代码用哪个求解器 | [优化器地图：哪个求解器在跑哪一段](12_solver_landscape.md) |
| 看共享库哪些在跑 | [共享组件清单](13_shared_inventory.md) |
| 对照其它框架 | [框架综述](14_survey.md) |

监控、急停、OTA 见 [系统域：监控、安全与 OTA](../system/01_system_domain.md)。消息怎么进算法见 [消息集成](../../05_automsgs/09_commsgs_integration.md)。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["框架概览"] --> B["框架架构"]
  B --> C["配置管线"]
  C --> D["模块 Server"]
  D --> E["插件系统"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,C entry
  class B,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

配置按五道闸顺序查找，先命中者生效。改了一个没生效，通常是更靠前的文件先命中。换算法改插件名，不必先改代码。启动卡住通常在解析配置或初始化变换栈。
