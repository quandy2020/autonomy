# 桥接架构

桥接是一个独立进程：接收 gRPC 请求，转成通道操作，再把结果与状态回传。本页说明它的内部
结构与线程模型。

## 组件

| 组件 | 职责 |
|---|---|
| 服务入口 | `grpc/server.*`：监听、会话、把请求分到处理器 |
| 处理器 | `grpc/handlers/rpc_*_handlers`：按域分十组 |
| 节点客户端 | `node_client.*`：写通道、发服务调用、订阅流 |
| 策略层 | `policy/`：auth、metadata、rate_limit、reliability |
| 状态中枢 | `grpc/state_hub.*`、`task_muxer.*`：把通道状态推给订阅者 |

五者中「处理器」数量最多，与十个 service 一一对应；`state_hub` 与 `task_muxer` 是流式接口的
支撑件，把通道数据与任务状态转成 gRPC 推送。

![一次请求的五段、十组处理器与四类策略](images/fig_bridge_arch.png)

左边五段是一条请求的实际顺序，右边上半是十组处理器与十个 service 的对应关系，下半是缺省
配置里值得先改的六项。先看右下第一行：缺省只监听 `127.0.0.1:5005`，认证模式是
`AUTH_MODE_NONE`，这两条决定了它默认只服务本机。

## 请求路径

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  C[客户端] --> E[服务入口]
  E --> P{策略检查}
  P -->|拒绝| X[错误响应]
  P -->|通过| H[处理器]
  H --> N[节点客户端] --> CH[通道]
  H -->|结果与状态| C

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class E entry
  class H process
  class CH data
  class P decision
  class X failure
  class C,N external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

策略检查放在处理器之前：拒绝应当尽早发生，而不是执行完再判断。

## 数据流

一条 gRPC 请求在桥接里只做一次翻译，方向由方法决定：

| 方向 | 入 | 出 | 说明 |
|---|---|---|---|
| 命令 | gRPC 请求（protobuf） | 通道写入 | 如导航目标写入 `/autonomy/task/navigation/goal` |
| 查询 | gRPC 请求 | 响应体（protobuf） | 只读快照，不改运行时状态 |
| 流 | 通道订阅 | gRPC 流帧 | `state_hub` 把通道数据与任务状态推给订阅者 |

命令路径固定为 `入口 → 策略 → 处理器 → 节点客户端 → 通道`，回程沿原路返回响应。
流式接口走事件队列，与请求队列分离；状态推送慢不会挤占命令处理。

## 线程

| 线程池 | 职责 | 规模 |
|---|---|---|
| gRPC 线程 | 处理请求 | 可配，默认 5 |
| 事件线程 | 推送状态 | 可配，默认 5 |
| 工作线程 | 长任务 | 默认 0，按需 |

第三项默认为零：桥接默认不在进程内排队长任务，避免请求堆积。

## 双队列

请求队列与事件队列分离：

| 队列 | 方向 | 阻塞影响 |
|---|---|---|
| 请求 | 外到内 | 影响响应时间 |
| 事件 | 内到外 | 影响状态新鲜度 |

两者分离的意义是「状态推送慢不拖累命令处理」。合并成一个队列时，大量状态更新会挤占
命令处理的时间。

## 与业务的边界

| 桥接负责 | 业务域负责 |
|---|---|
| 协议转换 | 业务逻辑 |
| 参数校验 | 状态判定 |
| 结果封装 | 动作执行 |

第二条是常见越界点：桥接只应校验「请求格式是否合法」，不应判断「当前能否执行」。

## 生命周期

| 阶段 | 行为 |
|---|---|
| 启动 | 加载配置、注册服务、连通道 |
| 运行 | 处理请求、推送状态 |
| 停止 | 停止接收、等待在途、注销 |

第三阶段决定客户端看到的是「连接被拒」还是「请求超时」。优雅停止应让在途请求完成。

## 源码地图

| 想看 | 路径 |
|---|---|
| 进程入口 | `autonomy/bridge/bridge_main.cpp` |
| 服务器 | `bridge_server.*` |
| 通道客户端 | `node_client.*` |
| 处理器 | `grpc/` 与 `rpcs/` |
| 策略 | `policy/` |
| 配置 | `conf/bridge.pb.txt` |

## 小结

桥接架构是「入口、策略、处理器、客户端」四段加两个队列。线程按请求与事件分离，长任务
默认不在进程内排队。

## 延伸阅读

- 参数：[参数配置](01_options.md)
- 协议：[RPC 协议](03_rpc_protocol.md)
- 处理器细节： [gRPC 实现](04_grpc.md)
