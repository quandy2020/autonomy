# 桥接指南

桥接把通道能力变成对外 gRPC 接口。缺省只监听 `127.0.0.1:5005`，认证关闭。暴露到网络前必须改 `host`、开 `auth_mode` 与 TLS。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 改监听地址、开认证 | [桥接参数配置](01_options.md) |
| 看请求经过哪几段 | [桥接架构](02_architecture.md) |
| 查状态码与流的终止条件 | [RPC 协议](03_rpc_protocol.md) |
| 起服务端、看线程与参数 | [gRPC 服务端](04_grpc.md) |
| 对照 ROS 服务 | [桥接综述](05_survey.md) |
| 看异步队列与准入 | [gRPC 实现](grpc/index.rst) |
| 查全部 RPC 字段 | [RPC 服务](rpcs/index.rst) |

第一次接入先读 [接入与验证](rpcs/01_connection_guide.md)。十个服务清单见 [服务概述](rpcs/02_service_overview.md)。异步框架见 [异步 gRPC 框架](grpc/01_overview.md)。

## 十个服务

| 服务 | 领域 |
|---|---|
| 导航 | 目标、路径、状态 |
| 跟随 | 目标选择与跟随控制 |
| 遥控 | 速度与模式切换 |
| 充电 | 回充命令与状态 |
| 地图与建图 | 地图增删改查与建图 |
| 系统 | 运行状态与控制 |
| 定位 | 位姿与重定位 |
| 传感器 | 传感器状态 |
| 探索 | 探索任务 |
| 语音 | 语音交互 |

`rpcs/` 下是 11 个文件。多出来的 `common.proto` 只放共享类型，不定义服务。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["桥接参数配置"] --> B["桥接架构"] --> C["RPC 协议"] --> D["gRPC 服务端"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C process
  class D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

桥接故障不应影响行驶。不要在桥接回调里做重计算或同步等待。
