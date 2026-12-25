# 桥接指南

桥接把本栈的通道能力变成对外接口：云端要下发任务、上位机要看状态、手机要遥控，都必须
经过这一层。它不参与控制回路，却是**唯一面向外部的入口**，因此它的稳定性与安全性直接
决定系统能不能交付。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 外部怎么连进来、认证怎么开 | [桥接参数配置](01_options.md) |
| 请求经过哪几段、处理器怎么分组 | [桥接架构](02_architecture.md) |
| 协议语义、状态码、流的终止条件 | [RPC 协议](03_rpc_protocol.md) |
| 服务端本身怎么起、线程与参数 | [gRPC 服务端](04_grpc.md) |
| 异步 gRPC 的队列与准入 | [异步 gRPC 框架](grpc/01_overview.md) |
| 十个服务各有哪些接口 | [服务概述](rpcs/02_service_overview.md) |
| 第一次接入要跑通的验证 | [接入与验证](rpcs/01_connection_guide.md) |
| 全部 RPC 的分组与字段 | [RPC 一览](rpcs/index.rst) |
| gRPC 框架的分层、队列与准入 | [gRPC 专题](grpc/index.rst) |
| 与 ROS 服务体系的差异 | [桥接综述](05_survey.md) |

缺省配置只监听 `127.0.0.1:5005` 且认证关闭（`AUTH_MODE_NONE`）。这两条决定了它默认只服务本机，
暴露到网络之前必须先改 `host`、开 `auth_mode` 与 TLS。

## 三个问题

| 问题 | 表现 |
|---|---|
| 外部怎么连进来 | 端口、认证、元数据 |
| 能做什么 | 服务清单与字段语义 |
| 出错怎么判断 | 状态码与错误信息 |

三个问题对应本章三块内容：接入、协议、实现。

## 两层结构

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  C["外部客户端"] --> G["gRPC 服务"] --> B["桥接进程"] --> CH["通道"] --> D["各业务域"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B process
  class CH,D data
  class C,G external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一层是网络协议，第二层是进程内部。两层都有失败点：网络层是连接与超时，进程层是通道
不存在或域未启动。

## 十个服务定义

| 服务 | 领域 |
|---|---|
| 导航 | 目标、路径、状态 |
| 跟随 | 目标选择与跟随控制 |
| 遥控 | 速度与模式切换 |
| 充电 | 回充命令与状态 |
| 地图与建图 | 同一 `MapService`：地图增删改查 + `StartMapping` / `FinishMapping` / `CancelMapping` |
| 系统 | 运行状态与控制 |
| 定位 | 位姿与重定位 |
| 传感器 | 传感器状态 |
| 探索 | 探索任务 |
| 语音 | 语音交互 |

十个服务覆盖「运行、维护、交互」三类需求。`rpcs/` 下是 **11 个文件**，多出来的 `common.proto`
只放 `Status` 等共享类型，不定义服务——把文件数当服务数是最常见的一处笔误。

## 四个设计约束

| 约束 | 原因 |
|---|---|
| 单向依赖 | 桥接依赖通道，通道不依赖桥接 |
| 不阻塞控制 | 桥接故障不影响行驶 |
| 可鉴别来源 | 请求带标识，便于审计 |
| 失败可判定 | 每个调用返回明确状态 |

第二条最容易被破坏：在桥接里做重计算或在回调里同步等待，会反压到通道，最终影响控制。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["参数配置"] --> B["架构"] --> C["RPC 协议"] --> D["服务清单"] --> E["gRPC 实现"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C process
  class D data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先配置，再理解结构，最后看具体服务。

## 常见误区

**误区一：以为桥接是可选的。**
单机演示可以没有桥接，交付系统一定需要——否则外部无法下任务。

**误区二：以为开更多服务更方便。**
每个服务都是一处攻击面与一处维护成本。按需开启，而不是全开。

**误区三：以为有端口就等于能连。**
还需要元数据、认证与外层网关。裸端口暴露会带来安全问题。

**误区四：以为桥接慢一点没关系。**
桥接本身不影响控制，但如果它占满 CPU 或阻塞通道发布，影响会传导到控制回路。

## 自检清单

- [ ] 知道桥接在系统中的位置与它不做什么
- [ ] 知道对外暴露前必须先做网络隔离
- [ ] 能说出至少五个服务的领域
- [ ] 知道「有端口不代表能连」
- [ ] 知道桥接故障不应影响行驶

## 小结

桥接是唯一对外入口，把通道能力包装成 gRPC 服务。它的设计原则是「不阻塞控制、失败可判
定、来源可鉴别」。

## 延伸阅读

- 参数：[参数配置](01_options.md)
- 结构：[架构](02_architecture.md)
- 协议细节：[RPC 协议](03_rpc_protocol.md)
- 下一章：[Navigator 导航编排](../16_Navigator/00_guide.md)
