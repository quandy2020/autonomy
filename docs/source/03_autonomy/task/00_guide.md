# 导航任务指南

任务层把去某点、回充、探索、跟随翻译成编排流程。它不实现算法，只决定做什么、按什么顺序、失败了怎么办。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看有哪些任务、哪些默认开着 | [任务概览](01_overview.md) |
| 把业务需求落成任务 | [导航任务快速开始](02_quickstart.md) |
| 看九个任务的含义 | [任务类型](03_task_types.md) |
| 改开关、改树、改通道名 | [任务配置](04_configuration.md) |
| 看任务所有权与抢占 | [任务架构](05_architecture.md) |
| 看一次任务怎么流转 | [执行模式](06_execution_modes.md) |
| 查对外接口与字段 | [任务接口参考](07_api_reference.md) |
| 看探索何时算完成 | [探索任务的阶段与完成判定](08_exploration_completion.md) |
| 配回充 | [自动回充](09_charging.md) |
| 看行为树怎么编排 | [Navigator 导航编排](navigator/index.rst) |

开关缺省值在 `TaskServer::DefaultOptions()`。八个为真，`manipulation` 关闭。`default_task_timeout_sec` 缺省为 0，该字段从未被读取。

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

编译开关和运行开关都开才会生效。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["任务概览"] --> B["任务类型"] --> C["任务配置"] --> D["执行模式"] --> E["任务架构"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,C entry
  class B,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先知道有哪些任务，再看怎么配，最后看怎么运行。原生探索装配见 [RGB-D 探索平台的原生装配](../../Meta/validation/17_native_rgbd_platform.md)。
