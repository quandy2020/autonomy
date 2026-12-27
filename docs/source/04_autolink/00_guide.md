# 通信层指南

通信层是本栈的地基：定位发布位姿、规划发布路径、控制消费轨迹、任务下发目标，全部经由
它。理解这一层，等于理解了「数据从哪来、到哪去、谁在等」。

本章按「先架构、再原语、后装配与工具」组织，九页覆盖六个原语与两侧的装配面。

## 本章解决什么

读者常带着四个问题进入这一章：

| 你手上的问题 | 读哪一页 |
|---|---|
| 数据怎么在进程之间流动，为什么不需要中间件服务器 | [通信架构](01_architecture.md) |
| 发布与订阅怎么写，回调与队列模式怎么选 | [节点与通道](02_node_channel.md) |
| 一次问答、一次长任务分别用什么原语 | [服务与动作](03_service_action.md) |
| 参数怎么改、日志在哪看 | [参数与日志](04_runtime_log.md) |
| 固定频率的任务怎么跑，几个任务谁先跑 | [定时器与调度](05_timer_scheduler.md) |
| 多个进程怎么起、组件与插件怎么装配 | [启动、组件与插件](06_launch_component.md) |
| 只有跨主机传数据时才要编的后端 | [可选 FastDDS](07_fastdds.md) |
| 命令行怎么查节点、通道、频率与录包 | [autolink 工具](08_tools.md) |

## 六个原语

| 原语 | 方向 | 语义 | 典型用途 |
|---|---|---|---|
| 节点 | 容器 | 读者、写者、服务、定时器的持有者 | 每个进程一个主节点 |
| 通道 | 单向广播 | 写一次，任意多个读者 | 传感器、位姿、路径 |
| 服务 | 请求响应 | 同步问答，有超时 | 查询地图、切换模式 |
| 动作 | 长任务 | 目标、反馈、结果、取消 | 导航到点、巡检 |
| 参数 | 配置 | 节点内常量，可远程读写 | 阈值、频率 |
| 定时器 | 周期 | 固定周期或单次 | 控制回路、心跳 |

选型规则只有一句：**数据在流动用通道，需要回答用服务，需要过程用动作。**

![九页的分组：会用、会跑、装配与工具](images/fig_comm_pages.svg)

六个原语分成两组：会用组（[节点与通道](02_node_channel.md)、[服务与动作](03_service_action.md)）决定数据怎么流动；
会跑组（[参数与日志](04_runtime_log.md)、[定时器与调度](05_timer_scheduler.md)）决定怎么调、怎么查、按什么节奏跑。
装配面（[启动、组件与插件](06_launch_component.md)）不改变原语语义，只改变它们怎么被拉起。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["通信架构"] --> B["节点与通道"]
  B --> C["服务与动作"]
  C --> D["参数与日志"]
  D --> E["定时器与调度"]
  E --> F["启动、组件与插件"]
  F --> G["autolink 工具"]
  B --> H["可选 FastDDS"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,G entry
  class B,D process
  class C,E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次读建议按顺序，第二次起按问题查表。每页末尾都有「小结」与「延伸阅读」。

## 与 ROS 2 的概念映射

概念对齐，语义不同。迁移时最容易踩的是第二、三行：

| ROS 2 | 本栈 | 差异 |
|---|---|---|
| node | node | 生命周期由 `autolink::Init` 统一管理 |
| topic | channel | 名字决定通道身份，类型仅作声明；发现默认走同机事件文件 |
| callback group | 无 | 回调在固定执行器线程上运行 |
| service | service | 同步语义，可延迟应答 |
| action | action | 反馈只保留最新一帧 |
| parameter | parameter | 节点内常量，分层配置 |

发现机制要说清：默认 `AUTOLINK_TOPOLOGY_BACKEND=local`，同主机的节点通过一个共享事件文件
互相看见；跨主机需要设成 `rtps`（编译要带 `AUTOLINK_ENABLE_FASTDDS`），此时 node /
channel / service 的变更经 FastDDS 广播。`rtps` 起不来时会退回 `local` 并打 `AERROR`。
所以不是「没有发现」，而是「默认不做跨机发现」。

## 本章其余页面
