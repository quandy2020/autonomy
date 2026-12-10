# 行为树引擎

引擎负责三件事：把 XML 变成树、在一个工作线程上按固定周期 tick、把每次状态迁移记成可观测的
事件流。实现位于 `task/behavior_tree/bt_runner.*`，核心是 `BtRunner` 一个类。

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
flowchart TD
  A[Run：StopWorker 回收上一个] --> B[置 kRunning，起工作线程]
  B --> C{cancel?}
  C -->|是| Z[kCanceled]
  C -->|否| D{paused?}
  D -->|是| E[跳过 tick]
  D -->|否| F[BeforeTick 准入]
  F --> G{cancel 或 paused 再查}
  G -->|撤销| Z
  G -->|放行| H[tickOnce]
  H --> E
  E --> I[status_logger.flush + OnTick]
  I --> J{RUNNING?}
  J -->|否| K[SUCCESS→kSucceeded / 否则 kFailed]
  J -->|是| L[带谓词的定时等待]
  L --> C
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

配置来自 `BtProfile`，由 `task_options` 的 `TaskBehaviorTreeProfile` 填充，最终来自
`task/conf/navigator.pb.txt`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `default_tree_file` | string | 主树 XML | 路径错时 `Run` 直接返回 `missing file` |
| `alternate_tree_file` | string | 备用树 XML | 不存在时不报错，仅在切换时失败 |
| `loop_period_ms` | uint32，10 | tick 周期，毫秒 | 调大降低 CPU，但条件响应变慢；调小会增加空转 |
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
