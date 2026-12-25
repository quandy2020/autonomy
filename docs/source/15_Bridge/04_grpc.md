(bridge-grpc)=
# gRPC 服务端

桥接的服务端由两部分组成：通用的异步 gRPC 框架，与桥接自己的处理器层。前者负责请求调度，
后者负责把请求落到通道上。本页给出结构、并发模型、参数与两处最容易踩的细节。

## 问题与适用场景

机器人对外提供的是「一个进程、多条消息通道」，而业务平台要的是「一次请求、一个响应」。两者
之间需要一个协议边界：把 HTTP/2 上的请求翻成通道读写，把结果翻回状态码。gRPC 是这个边界
最自然的选择，因为它有强类型 IDL（本仓库用 protobuf），也有成熟的异步 API。

| 场景 | 结论 | 理由 |
|---|---|---|
| 业务平台下发任务、查询状态 | 首选 | 请求响应语义清晰，有超时与取消 |
| 高频传感器数据回传 | 不适合 | 每秒上千帧走 RPC 开销过高，应走通道 |
| 跨语言客户端 | 适合 | proto 生成桩，无需理解 C++ 侧实现 |
| 单机进程间通信 | 过度设计 | 直接走 autolink 通道即可 |
| 需要鉴权与限流 | 适合 | 拦截器统一实现 |

## 并发模型

服务端有两种队列、三组线程，这是理解延迟来源的关键。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[网络线程 5 个] --> B[请求完成队列]
  B --> C[处理线程 5 个]
  C --> D[域客户端]
  D --> E[autolink 通道]
  E --> F[事件完成队列]
  F --> C
  C --> G[worker 线程池 2 个]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,G process
  class B,F data
  class D,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`num_grpc_threads` 是完成队列的轮询线程，负责「有新请求了」这件事；`num_event_threads` 负责
把通道上的事件推进处理流程；`num_worker_threads` 是阻塞型 Action 的接受与取消线程，默认取
`max(2, num_event_threads / 2)`，配置为 5 时得到 2。

两条队列分开的意义在于隔离：请求路径上的慢调用不会堵住事件推送。若合并成一条，一个慢的
业务请求会让所有事件延迟，表现为「状态不更新但调用能返回」。

![两条队列、三组线程与各自的调参入口](images/fig_grpc_queues.png)

看图时分清三组线程各管哪一格：网络线程只轮询请求完成队列，处理线程把请求翻成通道读写，
worker 池只接阻塞型 action 的接受与取消。请求排队看 `num_grpc_threads`，事件积压看
`num_event_threads`，action 阻塞看 `num_worker_threads`。

## 服务清单

`automsgs/proto/rpcs/` 下有 11 个 proto，其中 **10 个定义服务**；`common.proto` 只放共享类型
（`Status` 与空请求），不定义 `service`。下表按文件列全 11 个：

| proto | 覆盖能力 |
|---|---|
| `navigation.proto` | 目标下发（流式）、暂停/恢复/取消、状态快照；`Replan` 已声明但无处理器 |
| `follow.proto` | 人体跟随的开关与参数 |
| `teleop.proto` | 遥操速度与模式 |
| `exploration.proto` | 探索开始、暂停、状态 |
| `mapping.proto` | 建图控制与地图保存 |
| `localization.proto` | 初始化位姿、重定位 |
| `charge.proto` | 回充与对接 |
| `sensor.proto` | 传感器开关与配置 |
| `system.proto` | 健康检查、OTA、日志 |
| `voice.proto` | 语音指令的 `Execute`；`Cancel` 与 `GetStatus` 已声明但无处理器 |
| `common.proto` | 公共状态码与空消息（**不定义服务**） |

服务清单只说明 IDL 覆盖的能力，不等于都能调用：`grpc/server.cpp` 的 `RegisterHandlers<…>` 只展开
71 个处理器，proto 里有 74 个 `rpc`。未注册的方法返回 `UNIMPLEMENTED`，清单见
[异步 gRPC 框架](grpc/01_overview.md)的「声明了但没有处理器」一节。

每个服务是否对外可见由 `capabilities_options` 决定。`supports_*` 字段是 `optional bool`，
不设置等于启用，显式设成 false 才会声明「不支持」。这条规则容易误读：写成默认构造的空配置，
结果是全部能力都对外声明。

## 参数

参数定义在 `bridge/proto/grpc_options.proto`，默认值取自 `bridge/conf/bridge.pb.txt`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `port` | uint32，5005 | 监听端口 | 与客户端不一致时连接被拒 |
| `num_grpc_threads` | uint32，5 | 完成队列线程数 | 过少时并发请求排队，延迟上升 |
| `num_event_threads` | uint32，5 | 事件线程数 | 过少时状态推送滞后 |
| `num_worker_threads` | uint32，0 | Action 阻塞线程，0 表示按事件线程数推算 | 显式设为 1 会让并发 Action 串行 |
| `enable_health_check` | bool，配置 true | 是否暴露健康检查 | 关闭后编排系统无法探活 |
| `enable_server_reflection` | bool，false | 是否暴露反射 | 关闭后 `grpcurl` 无法列服务 |
| `require_robot_id_metadata` | bool，false | 是否强制携带机器人标识 | 打开后缺 metadata 的请求全部拒绝 |
| `enable_rate_limit` | bool，false | 是否限流 | 关闭后恶意客户端可打满线程 |
| `rate_limit_qps` | double | 每秒请求上限 | 设置过低会拒绝正常业务 |
| `max_receive_message_bytes` | int32，0 | 单条消息上限，0 取 100 MiB | 过小导致大请求被拒 |
| `max_send_message_bytes` | int32，0 | 单条响应上限，0 取 100 MiB | 过小导致大响应发不出去 |
| `keepalive_time_ms` | int32，0 | 保活间隔，0 关闭 | 过小会被中间设备判为异常 |
| `enable_ssl_encryption` | bool，false | 是否启用 TLS | 证书路径错时**服务照常起来**，只回落明文 |

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["请求到达"] --> B["元数据校验：来源标识 + 能力检查"]
  B --> C["处理器"]
  C --> D["域客户端"]
  D --> E["通道"]
  C --> F["状态与结果回写"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class C process
  class B,E,F data
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

元数据校验包含来源标识与能力检查，它是拒绝请求的最早时机：在进入处理器之前就挡掉，避免
无效请求占用线程。

两层状态必须分开读：

| 层 | 含义 | 判断方法 |
|---|---|---|
| 传输状态 | 调用本身是否成功 | gRPC status 是否为 OK |
| 业务状态 | 业务是否成功 | 响应体里的 `StatusCode` 是否为零 |

传输成功但业务失败是最常见的情况：调用返回 OK，业务状态里是非零错误码。客户端只看传输状态
会误判为成功。

## 使用指南

构建时用开关决定是否生成桥接进程，关闭不影响其他域，但对外接口消失：

```bash
cmake -S . -B build -DAUTONOMY_BUILD_BRIDGE=ON
```

启动后先用反射确认服务已注册：

```bash
grpcurl -plaintext localhost:5005 list
grpcurl -plaintext localhost:5005 describe automsgs.rpcs.navigation.NavigationService
```

调用时注意两点：带 `x-robot-id` metadata（若 `require_robot_id_metadata` 打开；键名是 `x-robot-id` 而不是 `robot_id`），以及读业务
状态码：

```bash
grpcurl -plaintext -H 'x-robot-id: robot-1' -d '{}' \\
  localhost:5005 automsgs.rpcs.navigation.NavigationService/GetStatus
```

`Navigate` 是 server streaming：一次请求下发目标，服务端持续推送进度，直到取消、失败或客户端
断开。`Pause`、`Resume`、`Cancel` 是一元调用，`goal_id` 留空表示当前目标。同一时刻
只允许一个活动目标，重复下发返回 `NAVIGATION_BUSY`（105）。

IDL 里还有一个 `Replan`，同样是 `goal_id` 留空即当前目标，但本仓库没有为它注册处理器，
调用会直接得到 `UNIMPLEMENTED`。需要重规划时走任务层的目标重下发。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 连接被拒 | 端口不符或进程未起 | 核对 `port`，用 `ss -lntp` 看监听 |
| 调用返回 OK 但业务失败 | 只读了传输状态 | 检查响应体里的状态码 |
| 状态长时间不更新 | 事件线程被阻塞 | 提高 `num_event_threads` |
| 大请求被拒 | 消息上限过小 | 提高 `max_receive_message_bytes` |
| 全部请求被拒 | 强制 metadata 但客户端未带 | 补 `x-robot-id`，或关闭该开关 |
| 服务列表为空 | 未开启反射 | 打开 `enable_server_reflection` |

## 小结

gRPC 服务端分四层，只有处理器层随业务增长。并发上靠双队列隔离请求与事件，靠三组线程分工。
最需要记住的两点：能力与元数据校验放在最前，传输状态与业务状态分开读。

## 延伸阅读

- 协议定义：[RPC 协议](03_rpc_protocol.md)
- 桥接参数全量：[桥接参数](01_options.md)
- 与任务栈的关系：[桥接架构](02_architecture.md)

接下来读：[桥接综述](05_survey.md)。
