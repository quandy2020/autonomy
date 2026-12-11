# 任务类型

任务层对外暴露 9 个任务类型，每个由 `TaskInterface` 的实现类提供，用 `RobotTaskType` 枚举识别。
本页把「配置开关、任务类型枚举、调度器归类」三张表对齐——它们不是一一对应的，这一点最容易
在排查「任务发了但没反应」时踩坑。

## 问题与适用场景

同一台机器人可能同时需要导航、跟踪、回充、建图，但它们不能同时驱动底盘。任务层因此要回答三个
问题：能力是否开启（编译期 + 配置）、类型如何标识（枚举）、能否并发（调度器规则）。三者分属
不同文件，混在一起看会得出错误结论。

| 场景 | 结论 | 理由 |
|---|---|---|
| 只要导航 | 只开 `enable_navigation` | 其余任务不实例化，省内存也省日志 |
| 导航 + 探索 | 两个都开 | 探索会委派导航，两者抢同一引擎 |
| 遥控随时接管 | 开 `enable_teleop` | 遥控属于导航类，抢占生效 |
| 建图与导航并存 | 可以 | MAP 不在导航类里 |
| 定位单独下发 | 不支持 | `LocalizationTask` 的类型是 `NONE` |

## 三张表的对应关系

配置开关在 `automsgs/proto/task/task_options.proto` 的 `TaskAppOptions`：

| 开关 | 字段号 | 实现类 | `GetTaskType()` |
|---|---|---|---|
| `enable_navigation` | 1 | `NavigationTask` | `ROBOT_TASK_NAVIGATION` (1) |
| `enable_tracking` | 2 | `TrackerTask` | `ROBOT_TASK_FOLLOW` (2) |
| `enable_teleop` | 3 | `TeleopTask` | `ROBOT_TASK_TELEOP` (3) |
| `enable_charging` | 5 | `ChargingTask` | `ROBOT_TASK_DOCK` (5) |
| `enable_mapping` | 6 | `MappingTask` | `ROBOT_TASK_MAP` (6) |
| `enable_localization` | 7 | `LocalizationTask` | `ROBOT_TASK_NONE` (0) |
| `enable_exploration_bridge` | 8 | `ExplorationTask` | `ROBOT_TASK_EXPLORATION` (4) |
| `enable_manipulation` | 9 | `ManipulationTask` | `ROBOT_TASK_MANIPULATION` (7) |
| `enable_voice` | 10 | `VoiceTask` | `ROBOT_TASK_VOICE` (8) |

三处不对齐的地方需要记住：

第一，`enable_tracking` 对应的枚举是 `FOLLOW`，`enable_charging` 对应 `DOCK`，
`enable_exploration_bridge` 对应 `EXPLORATION`。名字不同是因为开关按「业务域」命名、枚举按
「底盘动作」命名。回充这一路的判决与对接细节见[自动回充](11_charging.md)。

第二，字段号 4 是 `reserved`，旧的 `enable_exploration` 已改名为 `enable_exploration_bridge`，
编号保留不复用。读旧配置时会看到这个字段名不存在。

第三，`LocalizationTask::GetTaskType()` 返回 `ROBOT_TASK_NONE`（0）。这意味着它可以被注册、
被初始化、被调度器持有，但**不能通过任务类型下发指令**——它是导航与建图任务的内部依赖，
而不是一个可寻址的任务。

枚举里还有一个 `ROBOT_TASK_COVERAGE` (9)，对应覆盖建图任务，只在打开 `AUTONOMY_BUILD_COVERAGE`
时编译进来，`TaskAppOptions` 里没有对应的开关。

## 生命周期

每个任务有六个状态，定义在 `task/common/task_interface.hpp`：

| 状态 | 含义 |
|---|---|
| `kIdle` | 未启动 |
| `kRunning` | 执行中 |
| `kPaused` | 暂停，保留进度 |
| `kSucceeded` | 完成 |
| `kFailed` | 失败 |
| `kCanceled` | 被取消 |

后三个是终止态，由 `IsTerminalLifecycle()` 判定：

$$
\text{terminal}(s)=s\in\{\text{kSucceeded},\ \text{kFailed},\ \text{kCanceled}\}
$$

这个判定被调度器的回收逻辑直接使用：只有终止的任务才允许释放独占槽位，非终止态即使
「看起来不动」也仍然持有所有权。

## 互斥关系

调度器的冲突判定只有一行，但它组合了两套规则：

$$
\text{conflict}(L,R)=\bigl[\text{exclusive}\wedge\text{nav}(L)\wedge\text{nav}(R)\bigr]
\ \vee\ \bigl[\text{engine}(L)\wedge\text{engine}(R)\bigr]
$$

其中

$$
\text{nav}=\{\text{NAVIGATION},\text{EXPLORATION},\text{COVERAGE},\text{FOLLOW},\text{TELEOP},\text{DOCK}\}
$$

$$
\text{engine}=\{\text{NAVIGATION},\text{EXPLORATION},\text{COVERAGE}\}
$$

![任务冲突矩阵：深色格抢同一引擎，浅色格只共享输入](images/fig_task_conflicts.png)

左图把这条公式画成矩阵：深色格是「抢同一引擎」，这类冲突无论配置如何都存在；中蓝色格是
「同为底盘类」，只有 `exclusive_navigation_tasks: true` 时才冲突；浅色格可并行。

第二项解释了为什么探索与导航在默认配置下也不能同时跑：探索把目标委派给同一个
`NavigationTask` 实例，两条流程会写同一份黑板与同一条路径。这不是配置问题，是结构决定。

`MAP`、`MANIPULATION`、`VOICE` 不在导航类里，因此与任何任务都可并行——建图时仍然可以导航，
语音入口也永远可用。

## 参数

`SchedulerOptions` 在 `task_options.proto`：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `exclusive_navigation_tasks` | bool，false | 是否让六个底盘类任务互斥 | 关闭时 FOLLOW 与 DOCK 可能同时驱动底盘 |
| `allow_preemption` | optional bool，未设置即 true | 新任务是否可抢占持有者 | 关闭后新任务直接被拒，只能先手动取消 |
| `feedback_period_ms` | uint32，0 → 100 | 状态快照周期，毫秒 | 过小增加日志与序列化开销 |
| `default_task_timeout_sec` | float，0 | 声明位，**调度器不读** | 改成任何正数也不会让任务到期 |

`allow_preemption` 是 `optional`，这条设计有实际意义：老配置里没有这个字段，若按 proto3 默认
false 处理，升级后所有抢占都会失效。用 `optional` 让「未设置」与「显式关闭」区分开，默认落在
启用一侧。

## 使用指南

只开需要的任务，加载时就不会实例化其余实现：

```text
# task_options.apps
apps {
  enable_navigation: true
  enable_tracking: false
  enable_teleop: true
  enable_charging: true
  enable_mapping: true
  enable_exploration_bridge: false
}
```

确认某个任务真的被注册，看任务服务器的日志而不是猜：

```bash
autolink node info task
autolink channel hz /task/status
```

下发一个任务后没反应，按这个顺序查：

```text
1. 该任务的 enable_* 是否为 true        （没开就没有实例）
2. 该任务的 GetTaskType 是否可寻址      （LOCALIZATION 不能寻址）
3. 是否与当前持有者冲突                （看 Conflicts 规则）
4. allow_preemption 是否为 false        （被拒时不会自动排队）
```

第 2 条是本地化任务专属的坑：`enable_localization: true` 能让它被创建，但 `ROBOT_TASK_NONE`
意味着没有任何外部请求能按类型命中它。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 任务下发后立刻被拒 | 与持有者冲突且 `allow_preemption: false` | 打开抢占或先取消持有者 |
| 探索与导航互踢 | 两者抢同一 `NavigationTask` 引擎 | 属设计；用同一个任务下发，不要让两者并行 |
| 建图时导航失败 | 误把 MAP 归进了导航类 | 检查 `exclusive_navigation_tasks` 是否为 true |
| 定位任务无法下发 | `GetTaskType()` 返回 `NONE` | 改为通过导航或建图任务间接触发 |
| 任务一直不释放槽位 | 生命周期停在 `kRunning` | 查该任务的 Cancel 是否生效 |
| 状态快照不更新 | `feedback_period_ms` 过大 | 降到 100 |
| 配置里写了 `enable_exploration` | 字段已 `reserved` | 改用 `enable_exploration_bridge` |

## 小结

9 个任务、10 个开关与 10 个枚举值之间不是同构的：名字不同、编号有保留位、还有一个
返回 `NONE` 的定位任务。互斥由一条组合公式决定，其中「抢同一引擎」这一项与配置无关，是结构
性的。排查任务不下发时，按开关、类型、冲突、抢占四步查。

## 延伸阅读

- 调度器的实现细节：[任务架构](05_architecture.md)
- 执行模式与抢占语义：[执行模式](06_execution_modes.md)
- 任务层的对外接口：[API 参考](07_api_reference.md)
- 底盘互斥的上游闸门：[编排模块架构](../16_Navigator/01_architecture.md)

接下来读：[任务配置](04_configuration.md)。
