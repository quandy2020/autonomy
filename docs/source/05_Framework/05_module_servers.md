# 模块 Server

每个可执行模块都是「一个 Server + 它的插件」：planning、control、map、vehicle、localization、
task、bridge、transform、prediction。它们的 `main` 几乎是同一份代码，差别只在载入哪份配置、构造
哪个 Server。本页按 `planning_main.cpp` 的真实顺序拆开讲。

## 问题与适用场景

一个模块进程要做五件事：读参数、起通信基础设施、载入配置、准备坐标变换、构造业务对象。这五件事
的顺序有硬依赖——没有 `autolink::Init` 就没有节点可用，没有配置就无法构造 Server，没有静态 TF 就
算不出 `map → base_link`。写成统一骨架后，新增一个模块只需换掉配置名与 Server 类型。

| 场景 | 结论 | 理由 |
|---|---|---|
| 新增一个算法域 | 复制 `*_main.cpp` 骨架 | 六步顺序不用重新推导 |
| 只想加一个插件 | 改 `*.pb.txt` | 不动 main |
| 需要额外后台线程 | 放进 Server | main 只负责装配与优雅退出 |
| 需要多个 Server 同进程 | 不支持 | 配置与插件表是进程级的 |

## 六步装配

![模块装配顺序与接口面](images/fig_module_assembly.png)

| 步 | 代码 | 失败行为 |
|---|---|---|
| 1 | `CLI::App app{"autonomy.planning"}` + `BindCommonOptions` + `ParseOrExit` | 参数错误直接退出 |
| 2 | `autolink::Init(argv[0])` | 返回 false 即 `EXIT_FAILURE` |
| 3 | `LoadModuleConf("planning", conf_file, &options)` | 打印 `conf not found` 后退出 |
| 4 | 静态 TF 注入 + `AutolinkTfListener::Start` | **只告警**，进程继续 |
| 5 | `std::make_shared<PlannerServer>(options)` | 构造失败即异常终止 |
| 6 | `autolink::WaitForShutdown()` 后逆序释放 | — |

第 4 步的容错是刻意的：`AutolinkTfListener` 起不来只打一条
`map←base_link may be unavailable`，不阻止进程启动。这样即使 TF 上游晚起，规划器仍能加载插件、
暴露 service，便于单独排查。代价是「进程健康但算不出路径」，排查时要主动看这条 warning。

第 5 步把风险集中在构造期：插件注册表、代价地图、action server 全在构造函数里建好。好处是配置
错误在启动时就暴露；代价是「构造慢」，以及构造成功之后注册表不再变化（`GetPlanner()` 的注释写明
registry is immutable after construction）。

## 配置名回退

`ResolvePlannerConfFile()` 有一段容易忽略的兼容逻辑：

$$
\text{conf}=\begin{cases}
\texttt{planner.pb.txt} & \texttt{--conf}\in\{\varnothing,\ \texttt{autonomy.pb.txt},\ \texttt{exploration.pb.txt}\}\\
\texttt{--conf}\ \text{原样} & \text{否则}
\end{cases}
$$

也就是说，用系统级配置名启动 planning 时，它会自动去找模块级的 `planner.pb.txt`。这套映射是历史
遗留（早期用一份 `autonomy.pb.txt` 统管全部模块），但它解释了一个常见困惑：`--conf=autonomy.pb.txt`
启动 planning，日志里 `load conf:` 打的却是 `planning/conf/planner.pb.txt`。

## 静态 TF 的注入

`InitTransformStack` 做三件事：

1. `transform::Buffer::Instance()->Init()`，返回值非零只告警（单例可能已被别处初始化）。
2. `extrinsic_file` 为空就返回 `nullptr`——没有外参文件时不构造 `TransformServer`。
3. 否则把每条静态变换写进 buffer，authority 字符串是本进程名（`"planning_main"`），`is_static=true`。

把 authority 写成进程名的意义在于：同一个静态变换被多个进程注入时，日志里能看出是谁写的。

## 接口面

九个 Server 的对外能力差异很大，但都遵循「action 做过程、service 做一次性、topic 做数据流」：

| Server | action | service | 主要输出 |
|---|---|---|---|
| `planner_server` | `compute_path_to_pose`、`compute_path_through_poses`、`smooth_path` | `is_path_valid`、`compute_path_to_pose`、`clear_entirely_global_costmap` | `/plan`、`/global_costmap` |
| `controller_server` | `follow_path`、`spin`、`backup`、`wait` | — | `/cmd_vel` |
| `map_server` | — | — | `/map` |
| `vehicle_server` | — | — | 底盘接口与运动学限幅 |
| `localization_server` | — | — | `map → odom`、地图与轨迹 |
| `task_server` | `navigate_to_pose`、`navigate_through_poses` 等 | — | 任务反馈与结果 |
| `bridge_server` | — | gRPC 全部 | — |
| `transform_server` | — | — | 静态 TF |
| `prediction_server` | — | — | 接口已定义，流水线待实现 |

planner 与 controller 是唯一两个既有 action 又有 service 的模块。planner 的三个 service 各有用途：
`is_path_valid` 供行为树在跟随途中复核路径，`compute_path_to_pose` 是同步版本（便于脚本），
`clear_entirely_global_costmap` 是恢复动作的直接入口。

## 插件共享

`PlannerServer::GetPlanner(planner_id)` 的注释值得原文照抄的要点：注册表在构造后不可变，调用方
拿到的是**同一个实例**而不是新建一个，因此导航与探索共享同一份可见性图，不会出现「两份图各说
各话」。这条约束同时说明了两件事：不能靠 `GetPlanner` 做隔离，也不能在运行中换插件实现。

```cpp
// 共享而非新建：空 id 取配置默认值，未知 id 返回 nullptr
auto planner = server->GetPlanner("far_planner");
if (!planner) { /* 配置里的 id 不存在 */ }
```

## 可观测性

`PlannerServer` 内嵌 `PlannerMetrics`，三个原子计数在回调里自增：

| 计数 | 递增时机 |
|---|---|
| `plans_requested` | 每次收到规划请求 |
| `plans_succeeded` | 返回非空路径 |
| `plans_failed` | 返回空路径或异常 |

三者之差能直接看出失败率，且都是原子量，读取不需要锁。这套模式在别的 Server 里没有统一实现，
是 planning 独有的。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[main] --> B[autolink::Init]
  B --> C[LoadModuleConf]
  C --> D[Buffer::Init + 静态 TF]
  D --> E[AutolinkTfListener]
  E --> F[Server 构造：插件 + 代价地图 + action]
  F --> G[WaitForShutdown]
  G --> H[server.reset]
  H --> I[listener.Stop]
  I --> J[static_tf.reset]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,H,I process
  class D,F,G,J data
  class B,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

退出顺序与启动相反，且 `server.reset()` 必须在 `listener.Stop()` 之前：Server 的 action 回调里可能
正在查 TF，先停 listener 会让回调拿到空 buffer。

## 参数

模块级参数都在各自的 `*.pb.txt` 里，这里只列 main 层可控的几项：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--conf` | string，空 | 配置文件名或绝对路径 | 命中错误文件（见五级查找） |
| 日志级别 | 环境变量 `GLOG_v` / flag `--v`，0 | glog 详细度 | 过低时看不到 `load conf:` 路径 |
| `extrinsic_file` | string，空 | 静态外参文件 | 为空时不注入静态 TF，`map→base_link` 可能缺 |
| `default_planner_id` 等 | string，见各模块 conf | 默认插件 id | id 不存在时请求返回无效插件 |

## 使用指南

单独调试 planning 时，先确认它读的是哪份配置：

```bash
./autonomy.planning --conf=planner.pb.txt --v=1 2>&1 | grep 'load conf'
```

再确认接口已暴露：

```bash
autolink action list | grep compute_path
autolink service list | grep is_path_valid
autolink channel hz /global_costmap
```

`/global_costmap` 没有频率说明上游 `/map` 没进来，此时任何规划都会返回失败——这是「规划器不工作」
最常见的原因，比插件问题更常见。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即退出，日志有 `conf not found` | 配置查找五级全落空 | 用绝对路径 `--conf=` |
| 进程在但无 action | 构造失败或插件未加载 | 看构造期日志 |
| `map←base_link may be unavailable` | TF listener 起失败 | 确认定位与静态外参 |
| 路径全是失败但无异常 | `/global_costmap` 为空 | 查 `/map` 上游 |
| 换插件不生效 | 注册表构造后不可变 | 改配置后重启进程 |
| 退出时崩溃 | 释放顺序错（先停 listener） | 保持逆序释放 |

## 小结

九个模块共用一套六步装配：CLI → `autolink::Init` → 配置 → 静态 TF → 构造 Server → 逆序退出。
两处容易踩：配置名回退会把 `autonomy.pb.txt` 映射成 `planner.pb.txt`；TF listener 失败只告警，进程
会「健康地不带 TF」继续跑。插件注册表在构造后不可变，因此换实现必须重启。

## 延伸阅读

- 插件如何注册与解析：[插件系统](06_plugin_system.md)
- 配置五级查找：[配置管线](04_configuration.md)
- 规划器的三个 service 与三个 action：[NavFn 规划器](../08_Planning/03_navfn.md)
- 任务服务器的调度：[任务架构](../17_Tasks/05_architecture.md)
