# 任务架构

任务层是「一个服务器 + 一个调度器 + 一组任务插件 + 每个插件一棵行为树」的组合。调度器负责所有权，插件负责执行，行为树引擎负责推进。本页按所有权这条主线展开——理解「谁持有底盘」，就理解了任务层一半的行为。

## 问题与适用场景

九个任务共享一个底盘，因此必须有唯一的持有者。但「持有」不等于「正在执行」：任务可能在接受目标前就预占槽位、可能在暂停中仍需要底盘、可能把目标委派给另一个任务。用一把锁判断这些情况会卡死（在锁里等排空），用状态机判断又会漏掉「已终止但还没清理完」的窗口。调度器用**租约**（lease）解决这个问题：所有权是一个带待完成计数的对象，而不是一个布尔量。

| 场景 | 结论 | 理由 |
|---|---|---|
| 单任务下发 | 直连 `RequestActivation` → 执行 | 无竞争时只走一次加锁 |
| 中途换目标 | 抢占：先 cancel 再等排空 | 有 2 s 上限，超时拒绝 |
| 探索委派导航 | 子租约 | 父任务不释放，子任务持有同一引擎 |
| 暂停后恢复 | 租约保留 | 非终止态不释放所有权 |
| 任务终止 | 回收线程异步释放 | 不在任务线程里做清理 |

## 结构

结构上，TaskServer 负责组装九个任务并交给 TaskScheduler 管理所有权：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["task_main"] --> B["TaskServer"]
  B --> C["RegisterBuiltinTasks<br/>按 enable_* 建九个任务"]
  B --> E["TaskScheduler<br/>registry / roots Lease 树 / reclaim thread"]
  C --> I["各任务 BtRunner<br/>每人一棵行为树"]
  I -.->|探索委托导航| N["NavigationTask"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,E,I,N process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 层 | 实现 | 职责 |
|---|---|---|
| 服务器 | `TaskServer` | 载入配置、注册插件、对外暴露 action |
| 组装 | `RegisterBuiltinTasks` | 按 `enable_*` 开关创建并注册 |
| 调度 | `TaskScheduler` | 注册表、租约、冲突、抢占、回收 |
| 插件 | `TaskInterface` 的九个实现 | 各自持有 `BtRunner` 与树 |
| 引擎 | `BtRunner` | tick、取消、状态日志 |

组装代码很短，值得完整读一遍它的语义：

```cpp
const auto add = [&](auto* out, bool enable) {
    if (!enable || out == nullptr) return;
    *out = std::make_shared<TaskT>();
    register_app(*out);
};
add(navigation, apps.enable_navigation());
// … 其余八个任务同理
```

只有 `enable_*` 为真才实例化。这解释了「配置里关掉的任务为什么连日志都没有」——它根本没被构造。

## 租约

`Lease` 是理解调度器的关键，它只有七个字段，每个都对应一种真实竞态：

![租约的六个状态与三条判定规则](images/fig_task_lease.png)

图上那条链就是一次导航的完整所有权生命周期：预占不释放、激活才计数、退役不可逆、回收在另一个线程。下面逐字段说明为什么需要这么多状态。

| 字段 | 类型 | 作用 |
|---|---|---|
| `task` | `weak_ptr<TaskInterface>` | 域的生命周期属于注册表，租约不延长它 |
| `type` | `RobotTaskType` | 加锁前就捕获的身份，避免持锁查询 |
| `retired` | `atomic<bool>` | 许可查询无需加锁即可判断「已作废」 |
| `pending` | `size_t` | 尚未完成同步交接的准入数 |
| `preliminary` | `bool` | 从 `RequestActivation` 到 `SubmitGoal` 之间的预占标记 |
| `revision` | `uint64` | 让「锁外观测到的排空快照」失效 |
| `children` | `vector<weak_ptr<Lease>>` | 委派出去的子租约，释放时要求它们也排空 |

`pending` 与 `preliminary` 是两处容易被忽略的设计。前者记录「已经批准但同步交接还没完成」的准入次数——如果此时就释放所有权，新任务会和尚未落地的那次交接同时写底盘。后者是「预占」：调度器可能在任务真正提交目标之前就批准激活，这段窗口必须被标记，否则回收逻辑会误判。

`revision` 解决的是锁外观测的正确性。排空判定必须看任务内部状态，而看状态不能持调度器锁（否则任务回调会阻塞）。于是流程是：锁内取 `revision` 与子租约快照 → 锁外查询任务状态 → 重新加锁，若 `revision` 变了则整段判定作废重来。

## 抢占

抢占分成四步，顺序不能换：

1. 在锁内挑出受害租约（当前持有者及其子租约）。
2. **释放锁**，逐个调用 `victim->Cancel()`——任务取消可能阻塞几十毫秒，持锁会卡死其余请求。
3. 锁外轮询排空，上限 2 秒：

$$
\text{drain}(v)=\neg\,\text{active}(v)\ \wedge\ \text{PendingDrained}(v)
$$

4. 回到锁内，若 `pending` 全清且 `revision` 未变，创建新租约；否则返回 `nullptr`。

第 4 步的「返回 nullptr」是硬语义：**抢占失败不会排队，新任务直接被拒**。这与「踢掉旧的、新的顶上」的直觉不同，原因是排空未确认时无法保证底盘安全，宁可让上层重试。

2 秒这个数字在源码里出现两处，含义相同：一处是调度器等待域排空，一处是探索委派方等待子导航排空。两处都用轮询加短 `wait_for`（5 ms 一次）而不是 `sleep_for`，这样 `wake` 变化能被及时感知。

## 委派

探索任务不自己驱动底盘，它把目标交给同一个 `NavigationTask`。这层关系用子租约表达：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  E["ExplorationTask：根租约"] -->|附带父许可提交| N["NavigationTask：子租约<br/>type = NAVIGATION"]
  N -->|按版本查询并取消| P["轮询 MotionDrained"]
  P -->|≤ 2 s 排空| OK["交接完成"]
  P -->|超时| ERR["抛错：delegated navigation cleanup unconfirmed"]
  E -.->|根租约退役，子租约作废| N

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class E,N,P process
  class OK data
  class ERR failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

子租约的存在解释了冲突矩阵里那条「始终冲突」的规则：`NAVIGATION` 与 `EXPLORATION` 抢的是同一个原生导航实例，与配置无关。

委派通过三个钩子接线，都在 `InstallHooks` 里一次性装好：

| 钩子 | 作用 |
|---|---|
| `SetMotionAdmission(factory)` | 每次运动前向调度器申请许可 |
| `SetGuardedSubmitNavigation(...)` | 探索提交目标时附带父任务的许可 |
| `SetVersionedNavigationProbe(...)` | 按任务 id 查询子导航的结果与取消 |

`SetVersionedNavigationProbe` 的取消路径里有一段值得注意的处理：调度器抢占与探索方可能同时取消同一个子目标，重复的 `Cancel` 会合法地返回、但第一次调用可能还在 join 工作线程。因此它在锁外轮询 `MotionDrained()` 直到真正排空，超时则抛出 `delegated navigation cleanup unconfirmed`，而不是把这次交接当成永久失败。

## 回收

回收是一个后台线程，按 `feedback_period_ms`（默认 100 ms）周期唤醒：

$$
\text{reap}\ \text{每}\ \Delta t\ \text{一次}:\quad
\forall v\in\text{roots},\ \text{if}\ \text{drain}(v)\ \wedge\ \text{terminal}(v)\ \rightarrow\ \text{Retire}(v)
$$

三个条件同时满足才退役：租约已排空、任务处于终止态、`pending` 为零。缺任何一条都保留所有权——这正是「任务显示完成但底盘还占着」这种现象的来源：它在等排空确认。

线程本身有 `run_epoch` 保护：`Stop()` 递增 epoch 并唤醒，旧线程看到 epoch 变化立即返回，避免重复 `Start` 后出现两个回收线程。`Stop()` 里还有个细节——若在回收线程自身调用 `Stop()`，会 `detach` 而不是 `join` 自己。

## 数据流与接口

| 调用 | 方向 | 说明 |
|---|---|---|
| `Initialize(server_options)` | 服务器 → 调度器 | 应用配置，之后 `RegisterTask` 才生效 |
| `RegisterTask(task)` | 组装 → 调度器 | 插入注册表，若已初始化则调用任务的 `Initialize` |
| `RequestActivation(task)` | 任务 → 调度器 | 取独占槽位，冲突时按抢占规则处理 |
| `ReleaseActivation(task)` | 任务 → 调度器 | 只释放已确认排空的世代 |
| `CancelTask / PauseTask / ResumeTask` | 服务器 → 插件 | 经 `InvokeIf` 附加前置条件 |
| `GetActiveSnapshots()` | 服务器 → 调度器 | 取当前活动会话快照 |

`InvokeIf` 把「前置条件 + 操作」合成一次调用，避免了「先查后做」之间的竞态：

```cpp
CancelTask(type)  // == InvokeIf(type, &TaskInterface::IsActive, &TaskInterface::Cancel)
ResumeTask(type)  // 前置条件改为「当前处于 kPaused」
```

`GetActiveSnapshots()` 只返回 `roots` 里的非终止会话，每个快照含 `task_type`、`task_status`、`task_id`、`client_id`、`progress` 五个字段。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `scheduler.exclusive_navigation_tasks` | bool，false | 六个底盘类任务是否互斥 | 关闭时 FOLLOW 与 DOCK 可同时驱动底盘 |
| `scheduler.allow_preemption` | optional bool，默认 true | 是否允许抢占 | 关闭后新任务直接被拒 |
| `scheduler.feedback_period_ms` | uint32，0 → 100 | 回收线程周期与状态刷新周期 | 过小增加加锁与日志开销 |
| `scheduler.default_task_timeout_sec` | float，0 | 默认超时 | 0 表示不限，长任务可能永久挂住 |
| `apps.enable_*` | bool，全 false | 决定哪些任务被构造 | 关掉的任务连日志都没有 |
| `config_directory` | string | 树文件与配置根目录 | 路径错时所有树都加载失败 |

## 使用指南

启动顺序：先 `Initialize`，再 `RegisterTask`。反过来的话，任务不会被初始化——`RegisterTask` 只在「已初始化」时才调用 `TaskInterface::Initialize`。

```cpp
TaskScheduler scheduler(options.scheduler());
scheduler.Initialize(options);           // 1. 应用配置
RegisterBuiltinTasks(options.apps(),     // 2. 按开关创建并注册
                     [&](auto& t) { scheduler.RegisterTask(t); },
                     &nav, &track, &teleop, &charge, &map, &loc,
                     &manip, &explore, &voice);
scheduler.Start();                       // 3. 起回收线程
```

查询当前谁在跑：

```cpp
auto snapshots = scheduler.GetActiveSnapshots();
for (const auto& s : snapshots)
  LOG(INFO) << s.task_id() << " type=" << s.task_type() << " progress=" << s.progress();
```

排查「任务完成了但新任务起不来」，先看排空：

```text
1. 旧任务的 IsActive() 是否为 false
2. 旧任务的 MotionDrained() 是否为 true
3. 租约的 pending 是否为 0
三者全真才会退役；任一为假则拒绝新激活。
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `RequestActivation` 恒返回 false | 未 `Initialize`，或任务未注册完成 | 检查调用顺序与 `ready` 标志 |
| 抢占后新任务没起来 | 2 s 内排空未确认 | 检查旧任务的 Cancel 是否真能停下 |
| 任务完成但槽位不释放 | 非终止态，或 `pending` 非零 | 看 `GetLifecycle()` 与快照 |
| 两个回收线程并存 | 重复 `Start` 且 epoch 未递增 | 检查 `Stop` 是否被调用 |
| 探索取消报 cleanup unconfirmed | 子导航 2 s 内未排空 | 查子任务的 Cancel 链路 |
| 配置改了不生效 | `Initialize` 后再改了 proto | 改配置需重建调度器 |
| 死锁在任务回调里 | 在回调中持调度器锁调用任务方法 | 回调只读不可变句柄与原子量 |

## 小结

调度器用租约而不是布尔量表达所有权：`pending` 管同步交接、`preliminary` 管预占、`revision` 让锁外观测可验证。抢占是「锁外取消 + 2 秒排空 + 锁内确认」三段式，失败即拒绝。回收线程按三条件异步退役。理解这四个机制，就能解释任务层几乎所有「看起来卡住」的现象。

## 延伸阅读

- 任务类型与开关对应关系：[任务类型](03_task_types.md)
- 冲突规则的可视化：[执行模式](06_execution_modes.md)
- 行为树引擎如何被驱动：[行为树引擎](../16_Navigator/03_bt_engine.md)
- 底盘级闸门：[编排模块架构](../16_Navigator/01_architecture.md)
