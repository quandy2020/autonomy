# 框架核心指南

「框架核心」指 `autonomy/common` 与各域共用的装配方式：进程如何解析命令行、如何找配置、
如何起变换、如何加载插件、如何把算法包成服务器。理解这一层，就能判断一个问题是配置、
装配还是算法。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 框架分成哪几层、为什么这样分：不知道从哪读起 | [框架概览](01_overview.md) |
| 共享数学库哪些在用、改动会影响谁：要复用或修改样条、转向、SE(3)、估计器 | [共享数学与估计库](10_shared_math.md) |
| 观测数据怎么变成可信证据、丢帧谁记账：接视觉或激光观测、查覆盖与丢帧 | [观测契约与损失记账](11_observation_contract.md) |
| 位姿能不能停、线段扫过去撞不撞：接几何判定或目标适配 | [几何安全与目标适配](12_geometry_safety.md) |
| 某段代码底下用的是哪个求解器：改优化、查符号缺失 | [优化器地图](13_solver_landscape.md) |
| 共享库里哪些真的在跑、哪些可以裁：改代码前估影响、裁剪镜像 | [共享组件清单](14_shared_inventory.md) |
| 机器人炸了却不知道、现场还原不了：查监控聚合、急停与事件打包 | [系统域：监控、安全与 OTA](15_system_domain.md) |
| 与其它机器人框架差在哪：选型与汇报 | [框架综述](16_survey.md) |
| 配置到底从哪个文件读的：改了不生效 | [配置管线](04_configuration.md) |
| 一个域进程启动时做了什么：卡在初始化 | [框架架构](03_architecture.md)、[快速开始](02_quickstart.md) |
| 服务器与插件是什么关系：想换算法不知道改哪 | [模块 Server](05_module_servers.md)、[插件系统](06_plugin_system.md) |
| 消息如何进入算法：数据到了但算法没收到 | [消息集成](07_commsgs_integration.md) |
| 传感器、载具、音频为何单列：不清楚边界 | [传感器、载具与语音](08_sensor_vehicle_audio.md) |
| 坐标变换在哪配、查不到怎么办：点云与位姿对不上 | [坐标变换（transform 域）](09_transform.md) |

## 三层装配

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["进程层：main.cpp → 配置路径 → 变换栈 → 服务器"] --> B["服务器层：持有插件、暴露接口"]
  B --> C["插件层：navfn / mppi / costmap layer"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B process
  class A,C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

三层各有明确的失败特征：进程层失败表现为启动即退出，服务器层失败表现为接口无响应，
插件层失败表现为特定算法不可用。

## 与通信层的分工

| 层 | 负责 | 不负责 |
|---|---|---|
| 框架核心 | 解析、装配、生命周期 | 数据如何跨进程 |
| 通信层 | 通道、服务、动作、拓扑 | 配置来自哪、插件怎么选 |

两者通过「服务器在初始化时建通道」这一点连接：框架决定建什么，通信层决定怎么传。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["框架概览"] --> B["框架架构"]
  B --> C["配置管线"]
  C --> D["模块服务器"]
  D --> E["插件系统"]
  D --> F["消息集成"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C entry
  class B,D process
  class E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次读按顺序；之后按问题查表，配置问题直奔配置管线。

## 三个常见误区

**误区一：以为配置只有一个文件。**
配置按五道闸顺序查找，先命中者生效。改了一个没生效，通常是另一个更靠前的文件先命中。

**误区二：以为换算法要改代码。**
算法由插件名选择，改配置即可。需要改代码的情况是接口不够用，而不是算法不同。

**误区三：以为进程卡住是算法慢。**
启动阶段的卡顿通常在解析配置或初始化变换栈，与算法无关。

## 自检清单

- [ ] 能说出一次域进程启动的六个阶段（CLI → 通信 → 配置 → 变换 → 装配 → 运行），并知道哪一步失败只告警
- [ ] 知道配置文件的五道闸查找顺序
- [ ] 知道服务器与插件的职责边界
- [ ] 知道在哪一步能看到「实际加载了哪个配置」
- [ ] 知道传感器域与载具域的职责差异

## 小结

框架核心只做三件事：找到配置、装配组件、加载插件。把这三件事分开看，启动问题与算法
问题就不会混在一起。

## 延伸阅读

- 启动流程：[框架架构](03_architecture.md)
- 配置来源：[配置管线](04_configuration.md)
- 算法选择：[插件系统](06_plugin_system.md)
- 下一章：[Localization 定位](../06_Localization/00_guide.md)
