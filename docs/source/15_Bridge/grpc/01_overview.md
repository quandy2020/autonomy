# 异步 gRPC 框架

桥接服务端不采用「一请求一线程」。默认配置下，`71` 个已注册处理器与 `5` 条完成队列组合出
`355` 个**预投递**的待命请求；请求就绪后由完成队列线程取出并**只做转交**，真正的业务逻辑在
`5` 个事件线程上执行。理解这三段分工，就能判断一条慢请求究竟卡在哪一段。

本页讲 `autonomy/common/async_grpc` 这套框架本身：预投递、两段线程、队列绑定与关闭顺序。
准入判定（幂等、独占槽、急停）见[双队列与准入](02_dual_queue.md)，协议定义见[RPC 协议](../03_rpc_protocol.md)。

## 问题与适用场景

桥接的一半接口是长连接：导航、探索、跟随都会把一条流挂上几分钟。同步模型下这些流会各自
占住一个线程，十几个客户端就能把线程数推高到不可控；异步模型把「等待」从线程里挪走，
用固定线程数接任意多并发。

| 场景 | 结论 | 理由 |
|---|---|---|
| 长连接状态流 | 必须异步 | 同步模型下线程被流占满 |
| 短请求高并发 | 适合 | 线程数与并发解耦 |
| 单客户端调试 | 收益不明显 | 并发为 1 时两种模型差别很小 |
| 处理器里有阻塞等待 | 需下沉线程池 | 会占住事件线程，见下文 |

第三行是选型时的常见误判：并发低时异步框架的复杂度换不来收益，但一旦部署到多客户端场景，
同步模型会先崩在「线程数」上。

![预投递、完成队列线程与事件线程三段分工](../images/fig_async_grpc_stages.png)

图里三段各自只有一件事：`StartServing` 挂出待命请求；完成队列线程 `Next()` 之后立刻把 tag
推进事件队列；事件线程才 `Handle()`。右下角三条「不要做」是这套模型最容易被破坏的地方。

## 组件清单

| 文件 | 类 | 职责 |
|---|---|---|
| `server.h` / `server.cpp` | `Server`、`Server::Builder` | 唯一构造入口；装配端口、凭据、健康检查与反射 |
| `service.h` / `service.cpp` | `Service` | 每个 rpc 方法一份，负责预投递与事件分发 |
| `rpc.h` / `rpc.cpp` | `Rpc`、`ActiveRpcs` | 单个调用的事件状态机与生命周期 |
| `completion_queue_pool.*` | `CompletionQueue` | 一条 gRPC 完成队列加一个线程 |
| `completion_queue_thread.*` | `CompletionQueueThread` | 同上，`Server` 持有的形式 |
| `event_queue_thread.*` | `EventQueueThread` | 一条事件队列加一个线程 |
| `retry.h` / `retry.cpp` | `RetryStrategy` | 客户端重试策略（服务端不用） |
| `execution_context.h` | `ExecutionContext` | 每次调用可见的上下文，Bridge 用它装 `Context` |
| `opencensus_span.*` | `Span` | 可选 tracing；`BUILD_TRACING` 关闭时为空实现 |

最后两行要分清归属：`retry` 只被 `client.h` 使用，服务端路径上没有任何重试逻辑；`opencensus`
整段在 `#if BUILD_TRACING` 里，默认构建下不产生 span。

编译归属也有一个反直觉之处：这套代码位于 `autonomy/common/async_grpc/`，但 `common` 的
`CMakeLists.txt` 里有

```cmake
if(NOT BUILD_GRPC)
  list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/async_grpc/")
endif()
```

也就是说 `BUILD_GRPC=OFF` 时这 34 个文件整体不参与编译，`autonomy_bridge` 也就无法构建。

## 声明了但没有处理器

proto 里共有 74 个 `rpc` 声明，而 `grpc/server.cpp` 的 `RegisterHandlers<…>` 只展开 71 个处理器。
差出来的三个是：

| 服务.方法 | 声明位置 | 现状 |
|---|---|---|
| `NavigationService.Replan` | `rpcs/navigation.proto` | 无处理器；导航的重规划走任务层的重下发 |
| `VoiceService.Cancel` | `rpcs/voice.proto` | 无处理器 |
| `VoiceService.GetStatus` | `rpcs/voice.proto` | 无处理器 |

这套框架只把「有处理器的」方法注册进 gRPC 服务，所以调用这三个方法得到的是 `UNIMPLEMENTED`，
不是超时、也不是空响应。

机制在 `common/async_grpc/service.cpp`：`Service` 的构造函数遍历 `rpc_handler_infos_`，
每一条才调一次 `AddMethod`。没进 `RegisterHandlers` 的方法从未被 `AddMethod`，
gRPC 的服务定义里就没有这个方法，调用自然回 `UNIMPLEMENTED`。
判据因此不在调用方，而在注册表：表里没有就调不通。

对使用方的影响是「proto 里有、调用不通」。看到 IDL 就以为可用是这里最常见的误判；判断一个方法
是否真的对外可用，要看 `RegisterHandlers` 的列表，而不是看 `.proto`。

## 数学原理

**预投递的请求数。** 对每个 rpc 方法与每条完成队列，`StartServing` 各创建一个 `Rpc` 并调用一次
`RequestNextMethodInvocation()`；连接建立后 `HandleNewConnection` 立刻 `Clone()` 一个新的顶上。
因此在稳态下，任意时刻挂在 gRPC 里等待的请求数为

$$
Q_{\text{posted}}=M\times C
$$

$M$ 是注册的 rpc 方法数，$C$ 是完成队列数。代入当前仓库：$M=71$（`grpc/server.cpp` 里 `RegisterHandlers<…>` 展开的处理器个数）、$C=5$（`num_grpc_threads`），
得到 $355$。这个数决定了两件事：启动时一次性
占用的内存，以及**理论上可同时接住的连接数上限**——超过 $355$ 条并发调用时，gRPC 侧已经没有
预投递的槽位，新连接要等某个旧调用完成后才能被接住。

**轮转绑定。** 事件队列的选择是轮转的：

$$
e_k=k\bmod E,\qquad E=\texttt{num\_event\_threads}
$$

同一个 `Rpc` 在克隆时把 $e_k$ 固定下来，此后它的 `READ` / `WRITE` / `FINISH` 事件都落到同一条
队列。这带来一个直接推论：**单个 `Rpc` 的事件被串行化**，处理器内部不需要为「同一个调用的两次
回调并发」加锁；需要加锁的只有跨 `Rpc` 的共享状态（例如独占槽与幂等缓存）。

**排队上界。** 设每个事件的处理耗时为 $s$，事件线程数 $E$，到达率 $\lambda$（事件/秒），稳态
利用率 $\rho=\lambda s/E$。框架本身不对事件队列设上限，`EventQueue` 是链表式阻塞队列，因此
$\rho<1$ 时队列长度随 $\rho/(1-\rho)$ 增长，$\rho\ge1$ 时无界增长——表现是 p99 持续抬升而 CPU
不见满。这也是为什么「加线程」在这套模型里是有效手段，而「加队列深度」不是：`EventQueue` 就是
`BlockingQueue` 的默认构造，容量取 `kInfiniteQueueSize = 0`，根本没有深度参数可调。

**关闭的收敛时间。** 事件线程的循环用

$$
t_{\text{poll}}=100\ \text{ms}
$$

作为 `PopWithTimeout` 的超时，每次超时都会重新检查 `shutting_down_`。因此停机时单条事件线程的
收敛时间上界是 $t_{\text{poll}}$，与队列里剩余事件数的乘积无关——未处理的事件会在退出前被排空。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["连接建立"] --> B["Rpc::OnConnection"]
  B --> C["事件线程读请求体"]
  C --> D["Handler"]
  D --> E["写通道 / 调 WorkScheduler"]
  E --> F["事件线程写响应"]
  F --> G["Finish"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,D,G process
  class C,E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 段 | 谁在执行 | 可做的 | 不可做的 |
|---|---|---|---|
| `RequestNextMethodInvocation` | `StartServing` 调用线程 | 挂待命请求 | 在这里等业务 |
| `Next(&tag, &ok)` | 完成队列线程 | 设置 `ok`、推事件 | 解析消息、调处理器 |
| `PopWithTimeout` + `Handle()` | 事件线程 | 全部业务逻辑 | 长时间 `sleep`、等 action |
| `Finish` 之后的清理 | 事件线程 | 回收 `Rpc` | 依赖调用方仍在 |

`404` 行的顺序值得强调：`Finish` 一旦提交，客户端可能立刻返回，后续清理不能假设对端还活着。

## 参数

参数来自 `bridge/conf/bridge.pb.txt`，由 `tools::ApplyPlatform` 写入 `Server::Builder`。表中的值先看配置，配置未写才落到代码兜底。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `num_grpc_threads` | uint32，5 | 完成队列线程数，同时决定预投递总数乘数 | 过小时连接接不住，表现为客户端超时而非服务端报错 |
| `num_event_threads` | uint32，5 | 事件线程数，业务逻辑的并行度 | 过小时慢请求堆积，p99 抬升 |
| `num_worker_threads` | uint32，`max(2, num_event_threads/2)` | `WorkScheduler` 线程数，接阻塞型 action | 设为 1 时并发 action 串行 |
| `max_receive_message_bytes` | int32，0（0 取 100 MiB，`kDefaultMaxMessageBytes`） | 单条接收消息上限 | 小于实际上报负载时请求被拒，错误码是 `RESOURCE_EXHAUSTED` |
| `max_send_message_bytes` | int32，0（0 取 100 MiB） | 单条发送消息上限 | 大响应（如整张栅格地图）发不出去 |
| `enable_health_check` | bool，配置 true（proto 未设时 false） | 注册 gRPC 标准健康检查服务 | 编排系统的 `grpc_health_probe` 拿不到状态 |
| `enable_server_reflection` | bool，false | 注册反射插件 | 未编 `grpc_reflection` 时只打一条日志、不生效 |
| `enable_ssl_encryption` | bool，false | 换掉默认的 `InsecureServerCredentials` | 打开但证书缺失时**不会启动失败**，而是回落到明文 |

反射与健康检查都是「配置打开了也不一定生效」，但原因不同：

| 选项 | 依赖 | 不满足时 |
|---|---|---|
| `enable_server_reflection` | 编译期宏 `AUTONOMY_HAVE_GRPC_REFLECTION` | 只打一条 warning，不注册反射 |
| `enable_health_check` | 链接的 gRPC 库必须有 `grpc::EnableDefaultHealthCheckService` | 编译失败（符号不存在），不是运行期失效 |
| `enable_ssl_encryption` | 证书与私钥可读 | 回落明文并记一条 AERROR |

最后一行是真正需要警惕的：“开了 TLS”与“跑着 TLS”是两回事。日志里没有 `falling back to insecure` 才能说明加密生效。

## 使用指南

新增一个 rpc 方法时，框架侧只要求三件事：

| 步 | 做什么 | 怎么确认 |
|---|---|---|
| 1 | 在 `rpcs/*.proto` 里加 `rpc` 声明 | 只完成声明，此时调用仍返回 `UNIMPLEMENTED` |
| 2 | 在 `handlers/` 里实现对应的处理器类 | 处理器只依赖 `ExecutionContext`，不碰线程 |
| 3 | 把它加进 `grpc/server.cpp` 的 `RegisterHandlers<…>` | `M` 加一，预投递总数加 $C$；方法才真正可达 |

第 2 步的约束来自线程模型：处理器运行在事件线程上，里面任何阻塞都会占住 $1/E$ 的处理能力。
需要等外部条件（action 结果、通道回填）时，把它投到 `WorkScheduler` 并在完成回调里继续，
而不是在处理器里原地等。

排查「请求为什么慢」按三段定位：

```text
1. 客户端超时但服务端无日志 → 连接没被接住，看 num_grpc_threads 与并发数是否超过 M×C
2. 服务端有入口日志、无出口日志 → 处理器内部阻塞，看是否误用了 sleep 或同步 action 等待
3. 出入口都有、耗时仍长 → 通道侧慢，看 04_grpc 里的双队列与 WorkScheduler
```

停机时间超出预期时，先看是否还有长连接流没结束：`Server::Shutdown()` 调用的是无参
`server_->Shutdown()`，它会等所有在途调用结束，源码注释里提到的「hard deadline」并没有被传入。
正在跑的多点导航会把这个等待拉长到分钟级。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 高并发下客户端超时，服务端无入口日志 | 预投递槽位耗尽（超过 $M\times C$） | 提高 `num_grpc_threads`，或客户端侧限制并发 |
| p99 抬升但 CPU 不满 | 事件队列积压（$\rho\to1$） | 提高 `num_event_threads`，或把阻塞调用下沉 |
| 一条慢 action 让所有状态流卡顿 | 处理器在事件线程里等 action | 改用 `WorkScheduler` |
| 反射/健康检查配了但探测失败 | 编译期未启用对应插件 | 打开 `grpc_reflection` 特性或改用 `GetHealth` |
| 大响应发送失败 | 超过 `max_send_message_bytes`（默认 100 MiB） | 改成分页或提高上限 |
| 停机卡住数十秒 | 在途长连接流未结束 | 先取消任务，再停进程 |
| 调用返回 `UNIMPLEMENTED` | 该方法在 proto 里有，但没有对应处理器 | 补处理器并加进 `RegisterHandlers` |
| `BUILD_GRPC=OFF` 时 bridge 编不过 | `async_grpc` 源被整体过滤 | 打开 `BUILD_GRPC` |

## 小结

这套框架的收益来自把「等待」从线程里挪走，代价是多了一层必须理解的纪律：完成队列线程只转交、
事件线程才处理、阻塞操作下沉到工作池。四个数字里前三项记住即可定位大部分问题——预投递 $M\times C$、
事件线程 $E$、轮询超时 100 ms；第四个数字是默认 100 MiB 的消息上限，它决定了地图类响应能不能
一次发完。

## 延伸阅读

- 准入与背压：[双队列与准入](02_dual_queue.md)
- 一次调用的完整状态：[请求生命周期](03_rpc_lifecycle.md)
- 服务端行为与线程参数：[gRPC 服务端](../04_grpc.md)
