# 消息定义指南

域与域之间传什么、服务问什么答什么、动作带哪些字段，都先在 `automsgs` 里定义。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看消息分几类、和 ROS 怎么对照 | [消息概览](01_overview.md) |
| 新增一条消息并在通道上验证 | [快速开始](02_quickstart.md) |
| 改字段、管兼容 | [消息模型与版本演进](03_schema.md) |
| 选消息、服务、动作还是 RPC | [使用指南](04_usage.md) |
| 五个目录各装什么 | [消息体系架构](05_architecture.md) |
| 几何、基础、可视化字段 | [核心消息类型](06_core_msgs.md) |
| 传感器与地图字段 | [传感器与地图消息](07_sensor_map_msgs.md) |
| 导航与规划字段 | [导航与规划消息](08_nav_planning_msgs.md) |
| 消息怎么接进框架 | [消息集成](09_commsgs_integration.md) |
| 和主流消息对照 | [消息体系综述](10_survey.md) |
| 查某个字段的编号与类型 | [字段参考](11_reference/index.md) |

`srvs/` 有 18 个文件，但没有一条 `service` 语句。服务定义在 `rpcs/`，`srvs/` 只放请求与响应消息。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["消息概览"] --> B["快速开始"]
  B --> C["消息模型与版本演进"]
  C --> D["使用指南"]
  D --> E["字段参考"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次先看概览与快速开始。改字段先读版本演进，再落到具体消息页。

## 规模

| 类别 | 目录 | 文件数 |
|---|---|---|
| 消息 | `proto/msgs/` | 295 |
| 服务 | `proto/srvs/` | 18 |
| 动作 | `proto/actions/` | 1 |
| 任务 | `proto/task/` | 13 |
| 远程调用 | `proto/rpcs/` | 11 |

合计 338 个 proto 文件。

## 四个写作原则

| 原则 | 含义 |
|---|---|
| 只增不删 | 字段一旦发布就保留编号 |
| 语义靠新字段 | 含义变化时新增字段 |
| 单位写进注释 | 米、弧度、纳秒显式声明 |
| 时间与帧成对 | 几何数据带时间戳与坐标系 |

下一章：[Autodriver 指南](../06_autodriver/00_guide.md)。
