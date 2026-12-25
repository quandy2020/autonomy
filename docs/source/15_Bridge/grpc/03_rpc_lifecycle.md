# 请求生命周期

默认行为：每个 RPC 新建一个处理器实例，但所有请求共享同一个 `Context`（`grpc/server.cpp` 里
只构造一次）。命令类请求在处理器校验之后还要过三道闸——急停、`cmd_id` 去重、独占槽；任何一道
拒绝都只回一帧，不开会话。

本页范围：一次命令类调用的真实顺序、四段拒绝文本、取消怎么落地。处理器长什么样见
[处理器接口](04_handler_api.md)，注册见[处理器注册](07_handlers.md)。

![六个阶段与准入的检查顺序；顶部是四句拒绝文本，底部是三类失败](../images/fig_rpc_lifecycle.png)

## 一次调用的六个阶段

| 阶段 | 代码位置 | 做什么 | 失败时 |
|---|---|---|---|
| 实例化 | `async_grpc/server.h` 的工厂 lambda | 每次调用 `make_unique` 一个处理器 | 内存不足时抛异常 |
| 校验 | 处理器的 `OnRequest` | 查必填字段与范围 | 回一帧错误并结束 |
| 准入 | `BackgroundCommandSession::Start` | 急停、去重、独占槽 | 回一帧拒绝，不占用槽 |
| 受理 | 同上 | 发 `accept_ack` | 无 |
| 执行 | `ScheduleExecute` → `WorkScheduler` | 阻塞工作放到线程池 | 终止帧带错误码 |
| 收尾 | `release_muxer_when_done=true` | 释放槽与取消钩子 | 槽不释放，后续请求全被拒 |

第三阶段与第五阶段之间隔着一次 `emit`：客户端先收到「已受理」，再等进度帧。这个顺序让
「请求被拒」与「执行失败」在协议上可区分——两者都可能是 `FAILED`，但前者没有受理帧。

## 三道闸的顺序

`Start` 按固定顺序检查，顺序本身是语义的一部分：

1. **线程池在不在。** 空指针回 `work scheduler unavailable`。
2. **急停锁存。** `RejectOnEstop` 读 `TaskMuxer::IsEstop()`，回 `emergency stop active`。
3. **`cmd_id` 去重。** `TryBegin(cmd_id)` 在 60 秒 TTL 内见过同一个 id 就回 `duplicate cmd_id`。
4. **独占槽。** `TryAcquire(type, cmd_id, client_id)` 失败回 `another task is active`。

去重放在占槽之前是有意的：重复请求不该把槽抢走再放掉，否则一次网络重传就能打断正在跑的任务。
反过来，占槽失败会对刚写入的 `cmd_id` 调 `Forget`，允许客户端用同一个 id 在空闲后重试。

$$
\text{accept}=\neg\text{estop}\ \wedge\ \text{first}(cmd\_id)\ \wedge\ \text{slot\_free}
$$

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["gRPC 调用"] --> B["处理器 OnRequest"]
  B --> C["命令类：Start 三道闸"]
  C --> D["accept_ack"]
  D --> E["WorkScheduler 线程执行"]
  E --> F["域 stub 写 autolink 通道"]
  F --> G["反馈帧"]
  G --> H["终止帧"]
  H --> I["Finish"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C entry
  class D,E,I process
  class G,H data
  class A,F external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

处理器本身只做「取 stub、转发、回写」；闸门、线程池与会话都在 `Context` 与 `BackgroundCommandSession`
里。共享 `Context` 意味着多个请求会并发进同一个 `TaskMuxer`，互斥由它内部的 `mutex` 保证。

## 校验在前，闸门在后

导航的 `OnRequest` 是现成例子：`waypoints` 为空时直接构造一帧
`INVALID_ARGUMENT` + `NAVIGATION_STATE_FAILED` 并返回，连 ingress 日志都不记；只有非空请求才
`LogIngress` 并进入流式会话。

```cpp
if (request.waypoints_size() == 0) {
    // 回一帧 INVALID_ARGUMENT / FAILED 后 return，不建会话
}
```

这条分工决定排障方向：参数类错误永远只有一帧、没有受理帧；闸门类错误同样一帧，但错误文本是
上面四句之一；执行类错误先有受理帧，终止帧才带业务状态。

## 参数

| 项 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `cmd_id` TTL | 60 秒（`CommandIdempotencyCache` 构造参数） | 去重窗口 | 过短时网络重试会重复执行；过长时同名新命令被误拒 |
| 独占槽 | 全局一个活动任务 | 保证同一时刻只有一个运动任务 | 关掉后两个任务同时写速度通道 |
| 急停锁存 | `TaskMuxer::SetEstop` | 拒绝一切新任务 | 忘记清除时所有 Start 都回 `emergency stop active` |
| 释放时机 | `release_muxer_when_done=true` | 终止帧后自动释放 | 改成手动释放而漏调，槽永久占用 |

## 取消与急停

取消有两条路径，终点都是 `CancelRegistry`：

| 入口 | 动作 | 作用范围 |
|---|---|---|
| 各域 `Cancel` | 触发该 `goal_id` 的取消钩子 | 单任务 |
| `SystemService/EmergencyStop` | `SetEstop(true)` + `CancelAll` | 全部任务 |
| `SystemService/CancelAllGoals` | `CancelAll` | 全部任务，不锁存急停 |

钩子由各域在任务启动时注册，取消请求只负责触发；任务真正停下仍以终止帧为准。急停同时写内存位
与文件锁存（`SafetyLatch`，默认在 runtime 目录，可用 `AUTONOMY_SAFETY_LATCH_PATH` 覆盖）：
`EmergencyStop` 先锁存再 `CancelAllTasks`，`ClearEmergencyStop` 两者一起清。桥接重启后内存位
从 false 开始，文件锁存仍在，`SystemService/GetStatus` 通过系统监控把它报出来。

## 使用指南

判断一次调用卡在哪一段，看三样东西：有没有受理帧、终止帧的状态码、服务端日志里的拒绝文本。

```bash
grpcurl -plaintext -d '{"waypoints": []}' \
  localhost:5005 automsgs.rpcs.navigation.NavigationService/Navigate
```

空 `waypoints` 期望只回一帧，`status.code` 为 `INVALID_ARGUMENT`；若收到两帧以上，说明请求进到了
会话层，问题不在参数校验。急停状态下的期望文本是 `emergency stop active`，与并发冲突的
`another task is active` 不同，可据此区分是安全链还是调度链。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 只有一帧 `INVALID_ARGUMENT` | 必填字段为空 | 补字段，属客户端问题 |
| 一帧 `duplicate cmd_id` | 60 秒内重发了同一 id | 换 id，或等 TTL 过期 |
| 一帧 `another task is active` | 已有活动任务 | 先 Cancel 或等终止帧 |
| 一帧 `emergency stop active` | 急停锁存 | 调 `ClearEmergencyStop` |
| 有受理帧、无终止帧 | 执行线程卡住或流被丢弃 | 查线程池与通道订阅 |
| 后续请求全被拒 | 槽未释放 | 查终止路径是否走了 `Release` |

## 小结

一次命令调用是「校验 → 三道闸 → 受理 → 线程池执行 → 终止帧」。闸门顺序固定，四段拒绝文本
互不重叠，可据此定位是参数、安全、重复还是并发问题。取消与急停最终都落到 `CancelRegistry`，
而槽的释放只发生在终止路径上。

## 延伸阅读

- 双队列与准入：[双队列](02_dual_queue.md)
- 处理器怎么写：[处理器接口](04_handler_api.md)
- 服务清单：[服务概述](../rpcs/02_service_overview.md)
