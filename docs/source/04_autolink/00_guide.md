# 通信层指南

进程之间的数据、问答和长任务都走 `autolink`。同机默认用共享内存，不需要中间件服务器。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看一条消息怎么从写端到读端 | [通信架构](01_architecture.md) |
| 写发布订阅、查通道 | [节点与通道](02_node_channel.md) |
| 做一次问答或一次可取消任务 | [服务与动作](03_service_action.md) |
| 改运行期参数、找日志 | [参数与日志](04_runtime_log.md) |
| 按固定频率跑控制回路 | [定时器与调度](05_timer_scheduler.md) |
| 起停进程、换插件 | [启动、组件与插件](06_launch_component.md) |
| 跨主机传通道 | [可选 FastDDS（跨机 RTPS）](07_fastdds.md) |
| 用命令行查节点、通道、频率 | [autolink 工具](08_tools.md) |

数据在流动用通道，需要回答用服务，需要过程用动作。

## 六个原语

| 原语 | 语义 | 典型用途 |
|---|---|---|
| 节点 | 读者、写者、服务、定时器的容器 | 每个进程一个主节点 |
| 通道 | 写一次，任意多个读者 | 位姿、路径、点云 |
| 服务 | 同步问答，有超时 | 查地图、切模式 |
| 动作 | 目标、反馈、结果、取消 | 导航到点 |
| 参数 | 节点内常量，可远程读写 | 阈值、频率 |
| 定时器 | 固定周期或单次 | 控制回路、心跳 |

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

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,G entry
  class B,D process
  class C,E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次按顺序读。跨机才读 [可选 FastDDS（跨机 RTPS）](07_fastdds.md)。

默认发现后端是 `AUTOLINK_TOPOLOGY_BACKEND=local`。跨主机要设成 `rtps`，编译须带 `AUTOLINK_ENABLE_FASTDDS`。`rtps` 起不来时退回 `local` 并打 `AERROR`。

下一章：[消息定义指南](../05_automsgs/00_guide.md)。
