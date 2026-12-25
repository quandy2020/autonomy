# 双队列与准入

桥接内部有两条队列与五道闸。队列负责「进得去、出得来」，闸负责「谁能进」。本页按一次
Start 类命令的真实路径展开，每条规则都能在源码里找到对应实现。

## 问题与适用场景

业务平台会并发下发命令：导航还没结束又点了跟随，或者网络重传把同一条命令发了三遍。桥接
必须回答两个问题——这条命令该不该被执行、能不能现在执行。前者是幂等，后者是互斥。两者
都不能靠「先查后做」，因为中间有窗口；都必须做成原子的判定。

| 场景 | 结论 | 理由 |
|---|---|---|
| 网络重传同一命令 | 幂等缓存拦截 | `cmd_id` 在 TTL 内重复即拒 |
| 两条不同命令并发 | 独占槽只放一条 | `TaskMuxer` 单槽 |
| 急停期间下发命令 | 恒拒 | `estop` 是独立锁存 |
| 状态推送洪峰 | 丢最旧 | 事件队列只留最新 |
| 需要排队执行 | 不支持 | 桥接不排队，由平台侧调度 |

## 五道闸

![准入五道闸与两条队列的背压方向](../images/fig_bridge_admission.png)

| 闸 | 组件 | 判定 | 失败返回 |
|---|---|---|---|
| 1 | gRPC 完成队列 | 有空闲线程 | 请求排队或超时 |
| 2 | `CommandIdempotencyCache` | `cmd_id` 未在 TTL 内出现过 | 重复命令，直接短路 |
| 3 | `TaskMuxer` 独占槽 | 当前无活动任务 | 繁忙 |
| 4 | `TaskMuxer` 急停锁存 | `estop == false` | 恒失败 |
| 5 | `WorkScheduler` 线程池 | 有界队列未满 | 按线程池策略拒绝 |

第 3、4 道在同一次 `TryAcquire` 里完成，判定式是

$$
\text{acquire}(t)=\neg\text{estop}\ \wedge\ \bigl(\text{active}=\text{TASK\_TYPE\_NONE}\bigr)
$$

成立时记录 $(t,\ \text{cmd\_id},\ \text{client\_id})$ 三元组，供 `GetSnapshot()` 回读。三者的
用途不同：`t` 决定谁能释放槽位，`cmd_id` 用于与幂等缓存对齐，`client_id` 用于多客户端排障。

## 独占槽的状态机

槽位只有两个状态，但有三条转移路径，差别在于「谁有权清空」：

| 操作 | 前置条件 | 结果 |
|---|---|---|
| `TryAcquire(t)` | 槽空且未急停 | 槽 → `t` |
| `Release(t)` | 槽类型等于 `t` | 槽 → `NONE`；类型不符则无操作 |
| `Clear()` | 无 | 槽 → `NONE`，无条件 |

`Release` 的类型过滤不是冗余检查。想象一次合法交接：任务 A 结束、任务 B 已经拿到槽位，
此时 A 的延迟释放到达。若不做类型比较，A 会把 B 的槽位清掉，B 就变成「在跑但没有所有权」。
源码注释把它写成下面的分段形式：

$$
\text{Release}(t)=\begin{cases}
\text{槽}\to\text{NONE} & \text{active}=t\\
\text{无操作} & \text{否则}
\end{cases}
$$

`Clear()` 与 `CancelAll()` 路径不需要过滤——它们是「无论如何都要清空」的语义。

急停是独立锁存，与槽位互不干扰：`Clear()` 不会解除急停，必须显式 `SetEstop(false)`。这避免了
「清空任务顺手把急停也解了」这类事故。

## 幂等缓存

`CommandIdempotencyCache` 以 `cmd_id` 为键，记录首次出现的任务类型与到期时间：

$$
\text{TryBegin}(c)=\begin{cases}
\text{true, 记录}\ (t,\ \text{now}+\text{ttl}) & c\notin\text{cache}\\
\text{false} & c\text{ 仍在有效期内}
\end{cases}
$$

TTL 默认 60 秒。过期项不是定时清理，而是插入时顺带 `Sweep()` 惰性删除——省掉一个后台线程，
代价是缓存里可能短暂保留已过期条目，不影响判定（比较的是 `expires_at`）。

这里有一条必须遵守的约定：**第 2 道通过、第 3 道失败时，调用方要 `Forget(cmd_id)`**。否则
平台用同一个 `cmd_id` 重试会被自己的缓存挡住，表现为「第一次繁忙，之后永远重复」。
`BackgroundCommandSession` 就是这样做的。

## 两条队列

| 队列 | 方向 | 消费者 | 满了怎么办 |
|---|---|---|---|
| 请求队列 | 外 → 内 | gRPC 完成队列线程 | 拒绝，返回繁忙 |
| 事件队列 | 内 → 外 | 事件线程 | 丢弃最旧 |

两者的背压策略相反，原因在语义：命令丢了就无法完成，状态丢旧帧反而更好（新帧更接近现实）。

阻塞型操作不在这两条队列上跑。Action 结果等待、取消确认这类会阻塞几十毫秒的调用，统一交给
`WorkScheduler`——一个容量默认 1024 的有界线程池：

| 方法 | 语义 |
|---|---|
| `Schedule(work)` | 发射即忘，无返回值 |
| `Enqueue(work)` | 返回 `future`，需要结果时用 |

源码注释里的不变式很直接：handler 与 event 线程不得阻塞。违反它的后果是「命令超时但 CPU
空闲」——线程都在等结果，没有线程在处理新请求。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[gRPC 请求] --> B[幂等 TryBegin]
  B -->|重复| Z[返回重复]
  B -->|新| C[TaskMuxer TryAcquire]
  C -->|失败| Y[Forget + 返回繁忙]
  C -->|成功| D[WorkScheduler Schedule]
  D --> E[域 stub → autolink action]
  E --> F[结果回调]
  F --> G[TaskMuxer Release]
  G --> H[事件队列 / StateHub]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B entry
  class Z,C,Y,D,G process
  class F,H data
  class A,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 组件 | 文件 | 职责 |
|---|---|---|
| `WorkScheduler` | `grpc/work_scheduler.*` | 有界线程池，承接阻塞工作 |
| `TaskMuxer` | `grpc/task_muxer.*` | 独占槽 + 急停锁存 |
| `CommandIdempotencyCache` | `grpc/idempotency.*` | `cmd_id` 去重 |
| `CancelRegistry` | `grpc/cancel_registry.hpp` | 按 id 注册/触发取消 |
| `StateHub` | `grpc/state_hub.*` | 缓存 `/robot_state`，叠加槽位信息 |

`StateHub` 在读取时把 muxer 的字段叠加到缓存状态上，而不是在写入时合成。这样平台看到的
`active_task_type` 与 `active_task_status` 永远是「当下的槽位」而非「上次推送的槽位」，副作用是 `GetSnapshot()` 必须返回值
拷贝，不能返回内部引用。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `grpc.num_grpc_threads` | uint32，5 | 完成队列线程数 | 过少时并发请求排队 |
| `grpc.num_event_threads` | uint32，5 | 事件线程数 | 过少时状态推送滞后 |
| `grpc.num_worker_threads` | uint32，0 → `max(2, n_event/2)` | 阻塞型 Action 线程 | 显式设 1 会让并发 Action 串行 |
| 幂等 TTL | `seconds(60)`，构造参数 | `cmd_id` 记忆时长 | 过短则重传穿透，过长则同 id 无法复用 |
| `WorkScheduler` 容量 | `max_tasks = 1024` | 有界队列上限 | 过小在突发时拒绝，过大延迟内存上涨 |

## 使用指南

独占槽与急停锁存在 `SystemService` 上有对应的三个 RPC，平台无需了解内部实现：

| RPC | 作用 |
|---|---|
| `GetActiveGoal` | 返回当前占用槽位的任务（`ActiveGoal`） |
| `EmergencyStop` | 置急停锁存，之后所有 `TryAcquire` 恒失败 |
| `ClearEmergencyStop` | 解除锁存；**不会**顺带清槽位 |

```bash
grpcurl -plaintext -d '{}' localhost:5005 \\
  automsgs.rpcs.system.SystemService/GetActiveGoal
grpcurl -plaintext -d '{}' localhost:5005 \\
  automsgs.rpcs.system.SystemService/ClearEmergencyStop
```

`CancelAllGoals` 是第三种操作：它清空槽位并触发 `CancelRegistry` 里的全部取消钩子，但不改急停
——这三个动作的边界不能混用。

判定「命令为什么不生效」按五道闸顺序查：

```text
1. 相同 cmd_id 是否刚发过（60 s 内）→ 幂等
2. 是否有别的任务在跑          → 独占槽
3. 急停是否处于锁存状态        → estop
4. 线程池是否打满              → 1024
5. 域 stub 是否返回业务错误码  → 读响应体
```

第 2 条与任务层的互斥是两层独立机制：桥接的 `TaskMuxer` 管「谁能从外部进来」，任务层的
`TaskScheduler` 管「进来之后谁持有底盘」。两层都开时以更严的一方为准。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 重试永远返回「重复」 | 首次失败时没 `Forget(cmd_id)` | 检查会话实现 |
| 任务结束但新命令仍繁忙 | `Release` 的类型与槽位不符 | 核对上报的任务类型 |
| 急停解除后仍拒绝 | 只调了 `Clear()` 未调 `SetEstop(false)` | 显式解急停 |
| 命令超时但 CPU 空闲 | handler 线程里做了阻塞等待 | 改用 `Schedule`/`Enqueue` |
| 状态出现跳变 | 事件队列丢弃了中间帧 | 属预期；必要时降推送频率 |
| 内存随运行时间增长 | 幂等缓存无人 `Sweep` | 触发插入路径或显式清理 |
| 平台看到的活动任务过期 | 直接读了缓存状态而非叠加值 | 用 `StateHub::GetSnapshot()` |

## 小结

五道闸的顺序是「先便宜的、后贵的」：线程与缓存判定在前，独占与急停居中，线程池最后。独占槽
用类型过滤的 `Release` 防住延迟释放，急停作为独立锁存不随清空解除。两条队列的背压策略相反，
是因为命令与状态的语义不同。

## 延伸阅读

- 桥接整体结构：[桥接架构](../02_architecture.md)
- 服务端与线程模型：[gRPC 服务端](../04_grpc.md)
- 处理器如何接入这些闸：[处理器](07_handlers.md)
- 任务层的互斥：[任务架构](../../17_Tasks/05_architecture.md)
