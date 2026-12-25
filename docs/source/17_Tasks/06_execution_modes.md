# 执行模式

任务之间怎么排队、谁能打断谁，只由一个对象决定：`TaskScheduler`。它不按优先级排序，也没有「可恢复模式」——只有一道独占槽，加两个布尔开关。本页按 `task/scheduler/scheduler.cpp` 与 `automsgs/proto/task/task_options.proto` 的实际字段展开。

![一道闸门：RequestActivation 决定谁能动](images/fig_scheduler_admission.png)

上半部分是一次派发的分叉：空槽直接授予，非空则看 `allow_preemption`。下半部分两件事最容易被误解——被抢占之后要等排空才回收，探索任务不在闸门之外。

## 两个开关

| 参数 | 类型与默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `exclusive_navigation_tasks` | bool，`task_main` 默认 true | 导航类任务是否互斥 | 关掉后两个导航同时下发，`/cmd_vel` 被两路交替写 |
| `allow_preemption` | `optional bool`，未设置即 true | 槽被占时是否取消持有者 | 显式 false 时新任务直接返回失败，人工接管被挡住 |
| `feedback_period_ms` | uint32，0 → 100 | 回收线程轮询周期 | 调大后终态任务占槽更久，下次派发被误判为忙 |
| `default_task_timeout_sec` | float，未在调度器内读取 | 任务超时 | 见下文：当前不生效 |

`exclusive_navigation_tasks` 走命令行：`--exclusive_navigation_tasks=false` 可关，缺省 true。`allow_preemption` 的三态语义容易出错——**没写**等于 true，写 `false` 才是禁止抢占，两者不是一回事。

## 一次派发的顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  S["SubmitGoal"] --> R["RequestActivation"]
  R --> A["Acquire(task, true)"]
  A -->|槽空| OK["登记 root，返回 true"]
  A -->|槽满| P(["allow_preemption？"])
  P -->|false| F["返回 false"]
  F --> W["记 AWARN，任务不启动"]
  P -->|true| C["Retire 旧根，锁外 Cancel"]
  C --> D(["2 秒内排空且版本一致？"])
  D -->|是| OK2["登记新 root，返回 true"]
  D -->|否| F2["返回 false，保留旧根屏障"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class S,R entry
  class A,OK,C,OK2 process
  class P,D decision
  class F,W,F2 failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`TaskServer::SubmitGoal` 只在需要激活时调用一次；返回 false 不会重试，也不会排队。这一点决定了上层必须自己处理「忙」：客户端收到的是失败，不是「稍后执行」。

导航类任务有一条补丁路径：即使 `TaskServer` 跳过了 `RequestActivation`（例如由探索任务代为提交），导航任务仍必须在 `Admit` 阶段拿到运动许可。这条不变式写在 `scheduler.hpp` 的类注释里，代码在 `State::Admit` 与 `SetMotionAdmission` 的工厂里。

## 被抢占之后

抢占不是立刻生效的切换。持有者先被取消，调度器要确认它真的排空才回收：

| 阶段 | 判据 | 不满足时 |
|---|---|---|
| Cancel | 持有者进入终态 | 继续等，槽仍算被占 |
| Drained | 各 domain 不再 active，且 pending 为空 | 继续等 |
| Retire | `revision` 与快照一致 | 放弃本次回收，下一轮再来 |

`revision` 的作用是防止「持锁外快照 + 期间又变了」导致的错误回收。回收动作在独立的 `reclaim_thread_` 里按 `feedback_period_ms` 轮询，不在请求路径上阻塞——所以一次抢占后立刻再下发，仍可能收到一次「忙」。

## 探索与导航的交接

探索任务不是独占规则的例外。它通过 `SetMotionAdmission` 拿到与导航相同的工厂，派发子目标时走 `Delegate`：父任务让出，导航子任务持槽。

| 机制 | 作用 |
|---|---|
| `SetMotionAdmission(factory)` | 把 `Admit` 注入任务，不绕过闸门 |
| `SetGuardedSubmitNavigation` | 每次提交前再校验一次 `permit` |
| `SetVersionedNavigationProbe` | 按 id 查子任务结果，避免读到旧账 |

因此「探索跑着，导航还能接单」不会发生。两者争的是同一个槽，只是持槽者在两者之间交接；父任务被取消后迟到的子目标会被 `permit` 丢弃。

## 不存在的东西

| 常见说法 | 实际 |
|---|---|
| 任务有优先级，急停最高 | 没有优先级字段；急停走 `SystemService/EmergencyStop`，不在调度器里 |
| 有「可恢复模式」 | 没有挂起态；`Pause` / `Resume` 是各任务 RPC 自己的语义 |
| `NavigatorMuxer` 做互斥 | 全仓库从未实例化，`muxer_` 恒空；互斥由 `TaskScheduler` 完成 |
| 超时由调度器兜底 | `default_task_timeout_sec` 在调度器里没有被读取 |

第三条尤其值得记住：设计文档里写的 `NavigatorMuxer` 是 Nav2 的概念，本仓库保留了名字但没接线。

## 选择依据

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1{"需要人工接管？"} -->|是| A["保持 allow_preemption 为 true（默认）"]
  Q1 -->|否| Q2{"多任务并行下发？"}
  Q2 -->|是| B["确认业务上真的能接受两路速度指令"]
  Q2 -->|否| D["保持默认：独占 + 可抢占"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,D process
  class Q1,Q2 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 失效条件

| 条件 | 现象 |
|---|---|
| `allow_preemption: false` | 遥控或新导航被拒，日志只有一条 `RequestActivation failed` |
| `exclusive_navigation_tasks: false` | 两路 `/cmd_vel` 交替，机器人抖动 |
| 任务进入终态但没排空 | 槽一直占着，后续派发持续失败 |
| 客户端把失败当「排队中」 | 任务永远不执行，且没有任何重试日志 |

四条都不会让进程崩溃，只会让任务「发不下去」。

## 小结

执行模式只有一个维度：独占槽加可抢占开关。派发失败是即时的，不排队；抢占要等排空与 `revision` 校验；探索通过 `Delegate` 与导航共用同一个槽。优先级、可恢复模式、`NavigatorMuxer` 都不在实现里。

## 延伸阅读

- 调度器与任务注册：[任务架构](05_architecture.md)
- 探索如何借用导航： [多传感器探索](08_multisensor_exploration.md)
- 急停与系统控制： [系统服务](../15_Bridge/rpcs/06_system_api.md)

接下来读：[任务接口参考](07_api_reference.md)。
