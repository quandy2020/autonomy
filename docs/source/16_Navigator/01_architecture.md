# 模块架构

编排层由五部分构成：任务入口、互斥与准入、行为树引擎、节点、状态回报。与通用行为树框架相比，
本仓库多了三层保护——调度器管「谁在跑」、一次性准入管「准不准跑」、调度门控管「撤销之后还能不能发」。
本页按这三层展开。

:::{warning}
**`NavigatorMuxer` 在这套实现里没有接线。** `behavior_tree_navigator.hpp` 里确实定义了它，接口与
注释都写着「同一时刻只允许一个导航器」，但全仓库没有任何一处构造该对象，`muxer_` 恒为 `nullptr`，
`HandleGoalReceived` 里的判断直接短路。不要按类名找保护。
:::

## 问题与适用场景

行为树能编排流程，但管不了两件事：**多个目标同时下发**与**撤销时的竞态**。前者会让两棵树同时
写 `/cmd_vel`；后者会在取消之后仍然有异步请求被提交出去，机器人继续动。这两件事必须由编排层
自己解决，不能指望节点自觉。

| 场景 | 结论 | 理由 |
|---|---|---|
| 单机器人单目标导航 | 默认路径 | 互斥与准入全部自动生效 |
| 需要连续换目标 | 走 cancel → 新 goal | 门控会先排空前一次的异步发送 |
| 多机器人共享一个进程 | 需要额外隔离 | 互斥是进程级的，不区分机器人 |
| 只想看流程 | 读单点导航树那页 | 本页讲的是外围结构 |

## 分层

![三层保护各自负责什么](images/fig_nav_guards.png)

三列对应三个不同的失败问题：外层问「现在有没有人在跑」，中层问「这个目标准不准跑」，内层问
「撤销之后这个调用方还能不能发」。底栏说明一个容易误会的同名类为什么不起作用。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["/navigate_to_pose action"] --> B[NavigationTask · BtTaskApp]
  B --> C[TaskScheduler · 互斥与抢占]
  C --> D[MotionAdmission · 一次性准入句柄]
  D --> E[BtRunner · 工作线程 tick]
  E --> F[行为树节点]
  F --> G["MotionDispatchGate<br/>可撤销的运动所有权"]
  G --> H[规划 / 控制 action client]
  F --> I[反馈与结果]
  I --> A

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,D,E,F,H process
  class A,I data
  class G failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 层 | 实现 | 职责 |
|---|---|---|
| 任务入口 | `NavigationTask : BtTaskApp<Goal, Feedback, Result>` | 收目标、发反馈、回结果 |
| 互斥 | `scheduler::TaskScheduler` | `RequestActivation` 拿不到许可即失败；可抢占 |
| 准入 | `common::MotionAdmission` | 一次性句柄：接受或拒绝，之后不可改 |
| 引擎 | `behavior_tree::BtRunner` | 建树、tick、取消、状态日志 |
| 节点 | `navigation/plugins/` | 把 action 调用包装成三态 |
| 门控 | `common::MotionDispatchGate` | 撤销异步发送的所有权 |

## 互斥与准入

真正的互斥在 `TaskScheduler`：`TaskServer` 收到目标后调 `RequestActivation(task)`，内部是
`state_->Acquire(task, true)`，拿不到就返回失败。它的作用不是排队，而是让第二个目标立刻知道
「现在不能开始」，而不是两个目标各跑一半。开关是 `scheduler.exclusive_navigation_tasks`，缺省
为 `true`。

抢占走的是「先退役、再授予」：把前一轮的根任务与委派许可标记退役，在调度器锁外调用取消，然后
最多等 2 秒让原生清理完成，才发放新的 generation。清理未被确认时保留退役屏障并拒绝激活。

准入是另一个层次的问题。`MotionAdmission` 是一个一次性句柄：

$$
\text{admit}(m)=\begin{cases}
\text{accepted} & \text{首次判定通过}\\
\text{rejected} & \text{其余任何情况}
\end{cases}\qquad \text{判定后不可翻转}
$$

「不可翻转」是它存在的全部意义。目标被接受之后，即使上游又发了一次取消，接受这件事也不会
变成「没接受过」；反过来，被拒绝的目标不会因为后续状态变化而复活。析构时若从未 `Complete`，
按拒绝处理——避免出现「目标既没被接受也没被拒绝」的悬空状态。

## 运动所有权

`MotionDispatchGate` 是这层架构里最不显然的部分。它解决的问题是：

```mermaid
%%{init: {'sequence': {'actorMargin': 24, 'messageMargin': 20, 'mirrorActors': false}}}%%
sequenceDiagram
  participant U as 上层
  participant N as 导航节点
  participant G as 门控
  N->>G: t1 登记 Operation
  U->>N: t2 取消
  N->>G: t3 撤销并等待终止
  Note over G: kMotion 等终止，kPlanning 只撤销
  G-->>N: 完成
  Note over G: 旧结果作废
```

如果只靠一个 `cancel` 标志，t3 返回的结果仍可能被节点写回黑板并触发后续 `FollowPath`。门控
的做法是登记每一次异步发送，撤销时逐条调用带目标身份的取消回调，并等待终止：

| 概念 | 含义 |
|---|---|
| `Operation` | 一次已提交的异步发送，含取消回调与健康查询 |
| `Kind::kMotion` | 参与运动排空，撤销时必须等到终止 |
| `Kind::kPlanning` | 只撤销不排空，规划失败不影响运动安全 |
| `Permit` | 一次调用持有的许可，查询有界、非阻塞、不得重入门控 |
| 黑板键 | `motion_dispatch_gate`，由本次调用的所有者注入 |

两个 Kind 的区别是刻意的：撤销一次规划不需要等物理动作停下来，但撤销一次运动必须等——否则
新的调用方会在机器人还在动的时候拿到所有权。源码注释里写明：`Close` 只是关闭入口，**不是**
物理停止的确认。

`Permit` 还有三条约束：查询必须有界（不能阻塞）、不可重入门控、不可调用任务的控制或准入接口。
违反时返回 false 或抛异常都会永久撤销本次调用。

## 数据流

一次单点导航的数据只在三层之间走：调用方 → 编排 → 规划/控制。编排自己不产生路径，也不发速度。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  C["客户端 / Bridge"] --> N["/navigate_to_pose"]
  N --> ADM["准入：RequestActivation + MotionAdmission"]
  ADM --> BT["行为树 navigate_to_pose.xml"]
  BT --> CP["/compute_path_to_pose"]
  CP --> PL["/plan"]
  PL --> FP["/follow_path"]
  FP --> CV["/cmd_vel"]
  BT -->|feedback：距离与恢复次数| C
  BT -->|result：错误码| C

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class ADM entry
  class PL process
  class N,BT,CP,FP,CV data
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方向 | 接口 | 类型 | 说明 |
|---|---|---|---|
| 入 | `/navigate_to_pose` | `NavigateToPoseAction` | 目标位姿与行为树名；反馈按周期回传 |
| 内部 | `/compute_path_to_pose` | `ComputePathToPoseAction` | 由树里的规划节点发起，结果写回黑板 |
| 内部 | `/follow_path` | `FollowPathAction` | 把路径交给控制器，直到到达或失败 |
| 出 | `/cmd_vel` | `TwistStamped` | 由控制域发布，编排不直接写 |
| 出 | action result | `StatusCode` + `error_msg` | 取消、超时、准入失败各有独立码 |

数据流的两个断点值得记住：路径由规划域发布到 `/plan`，树内经黑板交给 `/follow_path`；速度只由控制域发布，编排只持有许可。

## 与各域的关系

| 域 | 编排如何使用 | 依赖的通道 |
|---|---|---|
| 定位 | `InitialPoseReceived`、`TransformAvailable` 检查就绪 | 位姿、`/tf` |
| 规划 | `ComputePathToPose` 请求路径 | `/compute_path_to_pose` |
| 控制 | `FollowPath` 请求跟踪 | `/follow_path` |
| 地图 | `ClearEntireCostmap` 清图 | `/global_costmap/clear_entirely_global_costmap` |
| 桥接 | 下发任务命令 | 任务 action / RPC |

编排不直接读写传感器，也不持有地图。它只通过节点发起 action 调用，因此换规划器或控制器
不需要改编排层。

## 参数

配置在 `task/conf/navigator.pb.txt`：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `global_frame` | string，`map` | 全局坐标系 | 与定位输出不一致时 TF 检查永远失败 |
| `robot_base_frame` | string，`base_link` | 机体坐标系 | 同上 |
| `bt_loop_duration` | int，10（不生效） | 树 tick 周期，毫秒 | 周期由 `BtDefaults` 按树写死 |
| `default_server_timeout` | int，20000（不生效） | 单个 action 超时，毫秒 | `BtDefaults` 固定 20000 ms |
| `local_survival_timeout` | int，120（不生效） | 本地存活时间，秒 | 黑板写死 120.0，改配置不变 |
| `goal_reached_tolerance` | double，0.20（不生效） | 到达容差，米 | 实际取控制器 `xy_goal_tolerance` 与 `navigation.cpp` 的 0.10 |
| `default_planner_id` | string，`far_planner` | 默认规划器（任务层） | 不存在时规划节点报无效插件 |
| `default_controller_id` | string，`policy_controller` | 默认控制器 | 同上 |
| `default_smoother_id` | string，`simple_smoother` | 默认平滑器 | 同上 |
| `enable_autolink_action_servers` | bool，true（不生效） | 是否对外暴露 action | 两个 action server 始终创建，关掉无效 |
| `plugin_lib_path` | string，空 | 节点库目录，空取安装目录 | 指向错误目录时插件全部加载失败 |

`default_planner_id` 这一行容易和规划服务度量混：这里写的 `far_planner` 是**任务层**的选择，会覆盖规划服务自身的编译期默认 `navfn_planner`（写在 `planning/conf/planner.pb.txt`）。两层都注册了插件，所以都能跑；判断实际用了哪个，看请求里有没有写 id。

## 使用指南

启动顺序有依赖：先起定位与地图，再起规划与控制，最后起任务。任务的树在启动时会检查
`InitialPoseReceived` 与 `TransformAvailable`，前置域没起来不会报错，只会停在这两个节点上。

确认链路是否通，按四层依次看：

```bash
autolink node info task                # 任务进程是否在
autolink action list | grep navigate   # action 是否已暴露
autolink channel hz /tf                # 前端坐标系是否在更新
autolink channel hz /cmd_vel           # 控制是否在输出
```

换树只改 `behavior_tree_file`，不必重新编译；换节点库才需要动 `plugin_lib_names`。这条边界让
「改流程」与「改实现」互不干扰。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 第二个目标直接失败 | `RequestActivation` 拿不到互斥槽 | 先 cancel 再下发 |
| 取消后机器人还动 | 运动发送未被门控回收 | 确认节点通过门控发起调用 |
| 目标被接受但树没跑 | 准入后未启动 runner | 查任务日志里的 runner 启动记录 |
| 规划节点反复超时 | 规划本身超过 20 s；配置改不动这个上限 | 查规划耗时，拆大地图或换规划器 |
| 换目标后立即失败 | 上一次的运动未排空 | 等 cancel 完成后重试 |
| 插件全部加载失败 | `plugin_lib_path` 指向错误 | 留空用安装目录 |

## 小结

编排层在行为树外面加了三道保护：互斥阻止并发导航，准入保证判定不可翻转，门控保证撤销后的
所有权回收。理解这三者，就能解释「为什么取消之后还会动一下」以及「为什么第二个目标立刻失败」
这类看起来像 bug 的行为。

## 延伸阅读

- 节点语义与组合：[行为树算法](02_bt_algorithms.md)
- 运行循环与取消：[行为树引擎](03_bt_engine.md)
- 具体流程：[单点导航树](04_navigate_to_pose.md)
- 节点清单：[插件节点](05_bt_plugins.md)
