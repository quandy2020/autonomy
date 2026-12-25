# 导航任务指南

任务层回答业务问题：**去某点、回去充电、扫一遍、跟着人走。** 它把业务意图翻译成编排流程，再把流程交给定位、规划、控制。任务层不实现算法，只决定「做什么、按什么顺序、失败了怎么办」。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 有哪些任务、哪些默认开着 | 本章「九个任务」与[任务概览](01_overview.md) |
| 想把一个业务需求落成任务 | [快速开始](02_quickstart.md) |
| 改开关、改树、改通道名 | [配置说明](04_configuration.md) |
| 任务之间的所有权与抢占 | [任务架构](05_architecture.md) |
| 一次任务在各阶段怎么流转 | [执行模式](06_execution_modes.md) |
| 对外接口与字段 | [任务接口参考](07_api_reference.md) |
| 探索建图的验收口径 | [多传感器室内探索任务](08_multisensor_exploration.md) |
| 探索任务内部怎么推进、怎么判完成 | [探索任务的阶段与完成判定](09_exploration_stages_completion.md) |
| 探索任务怎么接进原生平台 | [探索任务的原生接入与协作许可](10_exploration_native_integration.md) |
| 原生探索怎么构建、怎么验证 | [探索原生构建与验证](11_native_exploration_validation.md) |
| 早期验证（增量图、样条、协作许可） | [v2.38–v2.43](12_native_validation_v238_v250.md) |
| 接入验证（Vista、Session、autosim 启动） | [v2.44–v2.50](13_native_validation_v244_v250.md) |
| 中期验证记录（定位、建图、平台接入） | [v2.51–v2.76](14_native_validation_v251_v276.md) |
| 后期验证（外参、账本、训练入口） | [v2.77–v2.95](15_native_validation_v277_v2124.md) |
| 消费与自主探索（四帧、共享历史、真实场景） | [v2.97–v2.124](16_native_validation_v297_v2124.md) |
| RGB-D 探索平台怎么原生装配 | [RGB-D 探索平台的原生装配](17_native_rgbd_platform.md) |
| 回充决策与对接控制律 | [自动回充](18_charging.md) |

开关的缺省值写在 `TaskServer::DefaultOptions()` 里，而不在配置文件中：八个为真，`manipulation` 未被设置（即关闭）。调度器的 `default_task_timeout_sec` 缺省为 0，而且该字段从未被读取，改值不起作用。

## 九个任务

| 任务 | 业务含义 |
|---|---|
| 导航 | 到指定点 |
| 跟踪 | 跟随目标 |
| 遥控 | 人工接管 |
| 充电 | 回桩与离桩 |
| 建图 | 采集并生成地图 |
| 定位 | 重定位与位姿维护 |
| 操作 | 机械臂动作 |
| 探索 | 未知区域自动覆盖 |
| 语音 | 语音交互入口 |

九个任务通过配置开关独立启用，未启用的任务不会占用资源。

## 三层关系

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  N0["业务意图"]
  N1["任务"]
  N2["编排（行为树）"]
  N3["规划 / 控制"]
  N0 --> N1
  N1 --> N2
  N2 --> N3

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class N0 entry
  class N1,N2 process
  class N3 data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

任务负责「选流程与参数」，编排负责「顺序与条件」，算法层负责「怎么走」。

## 启用开关

| 层 | 形式 |
|---|---|
| 编译 | 域级开关，决定是否编入 |
| 运行 | 任务级开关，决定是否创建 |

两者都开才会生效。只开编译不开运行，任务存在但未创建；只开运行不开编译，启动会报找不到。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  N0["概览"]
  N1["任务类型"]
  N2["任务配置"]
  N3["执行模式"]
  N4["架构"]
  N0 --> N1
  N1 --> N2
  N2 --> N3
  N3 --> N4

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class N0,N2 entry
  class N1,N3 process
  class N4 data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先知道有哪些任务，再看怎么配，最后看怎么运行。

## 常见误区

**误区一：以为任务是算法。** 任务不含算法，它是流程与参数的组织者。改算法要去规划或控制层。

**误区二：以为任务越多越好。** 每个任务都会占用线程与通道。量产部署只开需要的几个。

**误区三：以为任务能并行跑。** 多数任务共享同一套导航资源，互斥由编排层的槽位保证。

**误区四：以为配置只在一个文件。** 任务配置分布在任务配置、行为树配置与站点配置三处。

## 自检清单

- [ ] 能说出九个任务各自的业务含义
- [ ] 知道编译开关与运行开关的区别
- [ ] 知道任务与编排的分工
- [ ] 知道多任务为什么需要互斥
- [ ] 知道配置分散在三处

## 小结

任务层是业务与算法的接缝：九个任务、两层开关、三层配置。理解这三点，后续调试不会找错层。

## 延伸阅读

- 任务清单：[概览](01_overview.md)
- 任务类型：[任务类型](03_task_types.md)
- 配置：[任务配置](04_configuration.md)
- 下一章：[Tools 开发工具](../18_Tools/00_guide.md)
