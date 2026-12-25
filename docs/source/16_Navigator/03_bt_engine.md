# 行为树引擎

引擎负责三件事：把 XML 变成树、在一个工作线程上按固定周期 tick、把每次状态迁移记成可观测的
事件流。实现位于 `task/behavior_tree/bt_runner.*`，核心是 `BtRunner` 一个类。

![XML、节点实现与 profile 三者如何对上](images/fig_bt_anatomy.png)

引擎只做装配与驱动，树的内容在别处：`task/conf/behavior_tree/` 下共 15 个 XML，其中 13 个是树、2 个是节点模型（`autonomy_tree_nodes.xml` 与 `tree_nodes_model.xml`）；右上说明节点名从哪来（内置
插件与各业务域的 `BT_REGISTER_NODES`），右下是 `navigate_to_pose.xml` 的骨架，底部是决定
周期与加载路径的 `BtProfile`。

## 问题与适用场景

行为树本身是同步的：`tickOnce()` 调用会一直执行到某个节点返回 `RUNNING`。放在任务线程里跑会
被阻塞住，放在控制线程里跑会挤占实时预算。引擎需要一个独立线程，并且要能被外部随时叫停——
新目标来了、上层取消、进程退出，三种情况都必须能中断当前 tick 循环。

| 场景 | 结论 | 理由 |
|---|---|---|
| 导航任务执行 | 首选 | 树与调用方线程隔离，取消可打断 |
| 需要确定性单步调试 | 用 `Pause`/`Resume` | 暂停不停止监控 |
| 高频控制回路 | 不适合 | 10 ms 的树周期不够快 |
| 单次纯计算 | 用服务 | 不需要状态机 |

## 数学原理

行为树库只提供 `tickOnce()`，它不知道时间。引擎的全部职责是把「一次调用」变成时间轴上的一段，
并用一个原子状态对外汇报。`WorkerLoop()` 把这段拆成五段，顺序固定：

| 段 | 做什么 | 失败时 |
|---|---|---|
| 1 建黑板 | 新建 `BT::Blackboard`，调 `SetupBlackboard` 注入目标 | 回调抛异常则整段记 `kFailed` |
| 2 建树 | `CreateTreeFromFile` 按 XML 装配节点 | XML 解析或节点未注册，抛异常，记 `kFailed` |
| 3 跑树 | `RunTree` 按拍驱动，直到不再是 `RUNNING` | 节点抛异常被 `try/catch` 兜住，记 `kFailed` |
| 4 停树 | `HaltTreeSafely` 让所有节点归位 | 停不下来强制改判 `kFailed` |
| 5 收尾 | 先写终态，再 flush 状态日志、调一次 `OnTick` | 回调抛异常则把终态改成 `kFailed` |

WorkerLoop 的五段按固定顺序执行，任一段抛异常都收束到 `kFailed`：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  S1["1 建黑板<br/>SetupBlackboard"] --> S2["2 建树<br/>CreateTreeFromFile"]
  S2 --> S3["3 跑树<br/>RunTree 循环"]
  S3 --> S4["4 停树<br/>HaltTreeSafely"]
  S4 --> S5["5 收尾<br/>写终态 → flush → OnTick"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class S1,S2,S3,S4,S5 process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第 5 段的顺序值得单独说：`state_.store(outcome)` 发生在最后一次 `OnStatusLog` 与 `OnTick` **之前**。
所以宿主在终止回调里读 `state()`，拿到的一定是这次调用的最终结果，不会是还在跑的 `kRunning`。

`running_` 与 `state_` 不是一回事，这是最容易混的一对：

| 标志 | 为假的含义 |
|---|---|
| `state_` 进入终态 | 树的结论已经定了：成功、失败或取消 |
| `running_` 为假 | 连收尾回调与树对象析构都做完了，外部可以安全销毁 |

两者之间有窗口：`state_` 已是 `kSucceeded`，`running_` 仍为真，此时宿主还可能收到终止回调。
判断「能不能销毁」只能看 `running_`，判断「任务成不成」才看 `state_`。

取消的优先级也在这段里定死：`cancel_requested_` 为真且结论不是 `kFailed` 时改判 `kCanceled`；
结论已是 `kFailed` 则保留失败。这条规则让「取消时正好在收尾抛异常」不会被伪装成一次干净取消。

## 线程模型

一把管理锁、一把等待锁，加上一个代数计数器，构成了整个并发设计：

| 成员 | 作用 |
|---|---|
| `management_mutex_` | 串行化 Configure / Run / SetHooks 与工作线程 join |
| `wait_mutex_` + `wake_` | 只为定时等待服务，持锁期间不调用任何宿主回调 |
| `wake_generation_` | 让 Pause/Resume 的通知不会在等待边界丢失 |
| `cancel_requested_` | 协作式取消标志，每拍前后各检查一次 |
| `paused_` | 跳过 tick，但照常做状态刷新与监控 |
| `worker_context_` | 线程局部指针，用于识别「回调里重入」 |

「持锁期间不调用宿主回调」这条约束很关键：回调里可能再次请求 Cancel，若此时还持着
`wait_mutex_`，就会自锁。因此取消走的是「设标志 + 唤醒 + 让拥有者 join」三段式。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 200}}}%%
flowchart TD
  B(["cancel_requested？"]) -->|是| Z["返回 kCanceled"]
  B -->|否| C(["paused_？"])
  C -->|是| I["flush 状态日志 + OnTick"]
  C -->|否| D["BeforeTick 准入，再查 cancel / paused"]
  D -->|拒绝或撤销| Z
  D -->|放行| H["tree->tickOnce()"]
  H --> I
  I -->|已取消| Z
  I --> J(["result == RUNNING？"])
  J -->|否| K["返回 SUCCESS / FAILURE"]
  J -->|是| L["wait_for：下一拍 / 取消 / wake"]
  L --> B

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D,H,K,L process
  class I data
  class B,C,J decision
  class Z failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 每拍的顺序

一个 tick 迭代里，六件事的顺序是固定的：

1. 检查 `cancel_requested_`，命中立即返回 `kCanceled`。
2. 未暂停时调用 `hooks->BeforeTick()`，由宿主做准入判断（例如校验可撤销的运动租约）。
3. 再查一次取消与暂停——准入回调不能变成「撤销后仍允许执行」的通行证。
4. `tree->tickOnce()`。
5. 刷新状态日志、调用 `hooks->OnTick()` 做监控。
6. 仍未结束时，用带谓词的 `wait_for` 睡到下一个周期。

第 3 步是最容易被忽略的一步：`BeforeTick` 内部可能触发回调把任务取消掉，若不复查，树会在
被撤销后继续跑一拍。

等待用的是谓词版本而不是裸 `sleep_for`：

$$
\text{wait}\bigl(\Delta t\bigr)\ \text{直到}\ \texttt{cancel}\lor\ \texttt{wake\_gen}\ne\text{观测值}
$$

这样 Pause/Resume 能立刻打断等待，不必等满一个周期。`wake_generation_` 在进入等待之前就被
记录，避免「刚检查完就收到通知」的丢失唤醒。

## 数据流与接口

引擎的输入只有三样：树文件路径、`BtProfile`、宿主钩子。输出只有四样：终态、运行标志、
状态事件流、每拍监控回调。

| 输入 | 从哪来 | 约束 |
|---|---|---|
| 树 XML 路径 | `Run(path)` 参数 | 必须是已存在的文件，否则只打 `nav bt missing file=` 并返回 false |
| `BtProfile` | `Configure(profile)` | 先停掉上一次调用再重配；从工作线程回调里调用会被拒绝 |
| 宿主钩子 | `SetHooks(host)` | 非拥有指针，宿主生命周期必须长于工作线程 |

黑板内容不在引擎里，由宿主的 `SetupBlackboard` 注入。导航任务实际写入的键如下，节点通过
`get("键名", …)` 读取，键名写错不会报错、只会取到默认值或抛 `RuntimeError`：

| 键 | 类型 | 谁写 | 用途 |
|---|---|---|---|
| `navigation_client` | 共享指针 | 导航、回充等宿主 | 动作节点调规划与跟随 |
| `charging_client` | 共享指针 | 回充任务 | 对接、退桩、电池目标 |
| `localization_client` | 共享指针 | 定位相关任务 | 切换与查询后端 |
| `global_frame`、`robot_base_frame` | string | 各宿主 | 拼 `PoseStamped` 的坐标系 |
| `default_planner_id`、`default_controller_id`、`default_smoother_id` | string | 各宿主或目标字段覆盖 | 选择插件 |
| `goal_reached_tol` | double | 各宿主 | 到点判据 |
| `dock_pose`、`dock_station_id`、`use_dock_id`、`dock_type` | Pose / string / bool | 回充任务 | 对接参数 |
| `goal_epoch` | int | 宿主 | 目标代数；`RateController` 用它判断要不要重置节流 |

`goal_epoch` 是唯一带「跨拍语义」的键：同一个目标重复 tick 时它不变，新目标到来必须递增，
否则限流装饰器会沿用上一个目标的计时。

三个入口的并发语义各不相同，写错就会出现「看起来没生效」：

| 调用 | 从外部线程 | 从工作线程回调里 |
|---|---|---|
| `Configure` | 先 `StopWorker` 再重配，可随时调用 | 直接返回 false，不做任何改动 |
| `SetHooks` | 运行中拒绝，日志 `nav bt reject_hooks reason=worker_active` | 直接返回，不生效 |
| `Run` | 先停掉上一次调用再起新的 | 被 `IsWorkerThread()` 识别并拒绝 |

`Configure` 不只保存 profile：它还注册内置节点、补一个 `Retry` 兼容别名，并关闭
`ReactiveSequence` / `ReactiveFallback` 的异常传播。后一条决定了一件事——子树里的顺序节点即使
抛异常，也不会把整棵树带崩，异常会沿返回值向上走，最终被 `RunTree` 的 `try/catch` 收成 `kFailed`。

| 输出 | 形式 | 读法 |
|---|---|---|
| 终态 | `state()` | 只在 `running_` 为假后是最终值 |
| 运行标志 | `IsRunning()` | 为真时说明还有回调或析构未完成 |
| 活动树 | `active_tree()` | 本次调用实际加载的 XML 路径 |
| 状态事件 | `OnStatusLog(events)` | 批量交付，字段含节点全路径、注册 id、前后状态、纳秒时间戳 |
| 监控 | `OnTick()` | 每拍一次，外加终止后一次 |

`Run` 的返回值只表示「有没有成功启动」，不表示任务成功：返回 true 时任务刚进 `kRunning`，
要等 `state()` 变终态才知道结果。启动失败只有两种日志：`nav bt not_configured`（没 `Configure`）
与 `nav bt missing file=<path>`（路径不存在）。

## 状态与生命周期

`BtRunState` 五个取值构成一次调用的完整生命周期：

| 状态 | 含义 |
|---|---|
| `kIdle` | 未运行过 |
| `kRunning` | 工作线程在跑 |
| `kSucceeded` | 树返回 `SUCCESS` |
| `kFailed` | 树返回 `FAILURE`，或节点抛异常 |
| `kCanceled` | 被外部取消，或被 `BeforeTick` 拒绝 |

两处细节值得记住。其一，`Cancel()` 若发现终止状态已经是 `kFailed`，不会把它改写成
`kCanceled`——收尾阶段抛异常属于故障，不是一次干净的取消。其二，所有异常都被 `RunTree` 的
`try/catch` 捕获并转成 `kFailed`，节点抛异常不会让工作线程带着未捕获异常终止进程。

`Run()` 开工前一定先 `StopWorker()`：把上一棵树 halt 完、join 掉线程，再复用取消标志、工厂
与活动树路径。这条顺序保证了「新目标到来时旧树已经完全停下」，否则两个目标会同时写同一份
黑板。

重入是显式禁止的：在回调里调用 `Run()` 会被 `IsWorkerThread()` 识别并拒绝。销毁同理——
在工作线程里析构 `BtRunner` 会让线程 join 自己，属于未定义行为。

## 状态日志

节点状态迁移通过 `BtStatusLogger` 汇聚，而不是每条都直接打日志：

| 步骤 | 行为 |
|---|---|
| `callback(...)` | 在节点状态变化时被行为树库调用，只把事件追加进 `pending_` |
| `flush()` | 在锁内把 `pending_` 与空向量交换，锁外调用回调 |
| 事件字段 | `node_name`（完整路径）、`registration_id`、前后状态、纳秒时间戳 |

锁内交换、锁外回调，是为了让上报链路（可能写共享内存或走网络）不阻塞节点执行。事件里的
`node_name` 取 `fullPath()`，所以同一个注册类型在多处使用时仍能区分位置。

## 参数

配置来自 `BtProfile`：`BtDefaults` 按任务类型把默认树、备用树与周期写进
`task_options.behavior_trees`；`navigator.pb.txt` 里的同名字段运行期不读。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `default_tree_file` | string | 主树 XML | 路径错时 `Run` 直接返回 `missing file` |
| `alternate_tree_file` | string | 备用树 XML | 不存在时不报错，仅在切换时失败 |
| `loop_period_ms` | uint32，按树：导航 10、跟踪 20、遥操 50、建图与定位 100 | tick 周期，毫秒 | 调大降低 CPU，但条件响应变慢；调小会增加空转 |
| `server_timeout_ms` | uint32，20000 | 单个 action 的超时 | 过小则规划稍慢即失败 |
| `plugin_libraries` | string[] | 需要加载的节点库 | 漏填时节点类型未注册，建树报 `Node not found` |
| `plugin_lib_path` | string | 库搜索目录，空表示安装目录 | 指向错误目录时插件全部加载失败 |

## 使用指南

引擎的对外接口只有六个：

```cpp
BtRunner runner;
runner.Configure(profile);      // 装节点库，构造工厂
runner.SetHooks(&host);         // 装宿主钩子（可选）
runner.Run(tree_xml_path);      // 起工作线程
runner.Pause();                 // 跳过 tick，保留监控
runner.Resume();                // 恢复，下一拍重新走 BeforeTick
runner.Cancel();                // 取消并 join
```

调用顺序有硬约束：`Configure` → `SetHooks` 必须在空闲期完成，运行中换 hooks 会被拒绝；
`Run` 会先回收上一次调用，所以不需要手动 `Cancel` 再 `Run`。

宿主钩子三个虚函数各司其职：

| 钩子 | 调用时机 | 典型用途 |
|---|---|---|
| `SetupBlackboard` | 建树之前 | 注入 `goal`、`goal_epoch`、各 id 默认值 |
| `BeforeTick` | 每拍 tick 之前 | 校验运动租约、检查上游是否已撤销 |
| `OnTick` | 每拍之后与终态之后 | 上报监控指标 |
| `OnStatusLog` | `flush` 时 | 把状态事件转成话题或日志 |

`BeforeTick` 的返回值语义是准入：返回 `false` 会让本次调用以 `kCanceled` 结束，而且**不会**
tick 树。实现它时应当快速返回，不要在钩子里重启或重配 runner。

排查任务卡住时先看两处：`IsRunning()` 是否仍为真（真则树还在跑），以及`state()` 是否长期停在
`kRunning`。再看状态日志里最后一个 `RUNNING` 的节点——它就是卡住的位置。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `Run` 返回 `not_configured` | 未调用 `Configure` | 先配置 profile |
| `Run` 返回 `missing file` | XML 路径不存在 | 核对 `default_tree_file` 与配置目录 |
| 建树报节点未找到 | 插件库未加载 | 检查 `plugin_libraries` 与 `plugin_lib_path` |
| 取消后状态仍是 `kFailed` | 收尾阶段抛了异常 | 属预期，需修节点而非重试 |
| 取消没生效 | 某个节点 tick 时间过长 | 节点内部要能快速返回；引擎只在拍边界检查 |
| 新目标把旧目标的黑板写乱 | 绕过了 `Run` 的 `StopWorker` | 一律经 `Run` 启动，不要自己起线程 |
| 状态日志丢事件 | 上报回调里做了阻塞操作 | 回调应尽快返回，重活放到别的线程 |

## 小结

引擎的复杂度几乎全部来自「如何安全地停下来」：一把管理锁保证 join 串行，一把等待锁加代数
计数器保证唤醒不丢，取消标志在每拍前后与准入回调之后各查一次。理解这三者，就能解释为什么
取消有时会晚一拍，以及为什么收尾异常会被记成失败而不是取消。

## 延伸阅读

- 节点语义与自定义节点：[行为树算法](02_bt_algorithms.md)
- 树实例与黑板注入：[单点导航树](04_navigate_to_pose.md)
- 节点清单：[插件节点](05_bt_plugins.md)
