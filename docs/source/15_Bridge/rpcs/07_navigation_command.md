# 导航命令

导航服务是外部下发「去某处」的入口。它把一个或多个航点变成一次任务，按航点数量分派到两个不同
的 action 服务，并通过流报告进度。本页讲桥接侧的这条路径；流的通用语义见
[流式接口](05_stream_api.md)。

## 问题与适用场景

「去一个点」和「依次去五个点」在任务层是两棵不同的树（`navigate_to_pose.xml` 与
`navigate_through_poses.xml`），在 action 层是两个不同的服务端（`/navigate_to_pose` 与
`/navigate_through_poses`）。对外却只暴露一个 `Navigate` RPC——分派逻辑放在桥接里，由
`waypoints` 的长度决定。

| 需求 | 传什么 | 走到哪 |
|---|---|---|
| 去一个点 | `waypoints` 长度 1 | `/navigate_to_pose` |
| 依次去多点 | 长度 > 1 | `/navigate_through_poses` |
| 中途换目标 | 先 `Cancel` 再发 | 同左 |
| 保持目标重算路径 | `Replan` | 原目标，不换服务端 |

![按航点数量分派：单点、多点与重规划走不同分支](../images/fig_nav_dispatch.png)

## 分派与校验

走哪条支路由航点数决定，不是由 traits 决定：

`navigate_to_pose` 与 `navigate_through_poses` 各有一个 traits 结构，两者都提供 11 个同名成员：
5 个类型别名（`Client`、`Request`、`Response`、`Goal`、`Feedback`）与 6 个函数（`ServerName`、`ServerNotReadyMessage`、`ConvertToGoal`、`MakeAccept`、`MakeAfterAccept`、`MakeFeedback`）。

$$
\text{server}=\begin{cases}
\texttt{/navigate\_to\_pose} & |\\mathbf{w}|=1\\
\texttt{/navigate\_through\_poses} & |\\mathbf{w}|>1
\end{cases}
$$

| 校验 | 失败表现 |
|---|---|
| `waypoints` 必须非空 | 请求被拒 |
| `NavigateOptions` 各字段可选 | 未设时用实现默认 |
| 同一时刻只有一个目标 | `NAVIGATION_BUSY`（105） |

服务端未就绪时返回的 detail 是固定字符串，例如 `navigate_to_pose action server is not ready`。
这条信息直接指向「任务进程没起来」或「树没加载」，比一个笼统的失败码有用得多。

## 进度怎么算

每帧响应由 `MakeFrame` 构造，八个字段里有三个可以用来算进度，优先级不同：

| 字段 | 来源 | 何时可信 |
|---|---|---|
| `remaining_distance_meters` | 控制器/规划 | 存在时最准 |
| `estimated_time_remaining_seconds` | 同上 | 存在时用于 ETA |
| `waypoint_index` / `number_of_waypoints` | 逐帧递增 | 兜底估算 |

$$
\text{progress}\approx\begin{cases}
1-\dfrac{d_{\text{remain}}}{d_{\text{total}}} & d_{\text{remain}}\ \text{存在}\\
\dfrac{i}{N} & \text{否则}
\end{cases}
$$

$i/N$ 这种估法在最后一段误差最大——最后一个航点之前的所有进度都可能只占实际里程的一小部分。
所以实现里 `number_of_waypoints` 支持由调用方覆盖（`total_waypoints > 0` 时优先），用于「本来只
发了一个点，但实际里程对应原计划的第 3 段」这类场景。

`goal_id` 在每一帧上都原样回显。客户端应当用它对齐请求，而不是靠流对象身份——重连后是新流，
但 `goal_id` 不变。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[NavigateRequest] --> B{waypoints 非空?}
  B -->|否| R[拒绝]
  B -->|是| C[TaskMuxer TryAcquire NAVIGATION]
  C -->|busy| R2[NAVIGATION_BUSY 105]
  C -->|ok| D{长度}
  D -->|1| E[/navigate_to_pose/]
  D -->|>1| F[/navigate_through_poses/]
  E --> G[反馈 → 流帧]
  F --> G
  G --> H[ARRIVED 或终止帧]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class C,R2 process
  class E,F,G,H data
  class B,D decision
  class R failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方法 | 模式 | 说明 |
|---|---|---|
| `Navigate` | 服务端流 | 下发航点，收进度 |
| `Pause` / `Resume` | 一元 | `goal_id` 留空表示当前目标 |
| `Replan` | 一元 | 保持目标，重新算路径；**本仓库无处理器，调用返回 `UNIMPLEMENTED`** |
| `Cancel` | 一元 | 释放槽位与运动所有权 |
| `GetStatus` | 一元 | 快照，断流后对齐 |

`Pause`、`Resume`、`Replan`、`Cancel` 四个生命周期方法共享同一个 `GoalRequest`，唯一字段是 `goal_id`；其中 `Replan` 只有声明，没有注册处理器。留空等于「当前目标」这条约定
让单目标场景不必记 id，但也意味着并发场景必须显式传——否则会操作到别人的目标。

## 请求字段

请求侧的 `NavigateOptions` 在 proto 里声明了五个可选字段：

| 字段 | 类型 | 声明意图 |
|---|---|---|
| `maximum_linear_speed` | optional float | 覆盖本目标的线速度上限 |
| `maximum_angular_speed` | optional float | 覆盖角速度上限 |
| `goal_position_tolerance_meters` | optional float | 覆盖位置容差 |
| `goal_heading_tolerance_radians` | optional float | 覆盖朝向容差 |
| `timeout_seconds` | optional float | 本目标整体超时 |

这里必须写清一个工程现状：**当前桥接不会把这些选项转发给任务层。** 两个 traits 的
`ConvertToGoal()` 只做一件事——把 `waypoints` 逐个拷进 action goal：

```cpp
Goal goal;
goal.mutable_poses()->Reserve(request.waypoints_size());
for (const auto& pose : request.waypoints()) {
    *goal.add_poses() = pose;
}
return goal;
```

goal 里没有承载速度上限、容差或超时的字段，`options` 也没有被读取。因此一次 `Navigate` 调用的
有效参数全部来自服务端配置，按这个顺序生效：

| 层 | 位置 | 决定什么 |
|---|---|---|
| 行为树 | `navigate_to_pose.xml` 内联值 | 到达容差、重规划频率、恢复动作 |
| 编排 | `task/conf/navigator.pb.txt` | 插件 id 与插件库清单；容差、超时、tick 周期不生效 |
| 控制 | `control/conf/controller.pb.txt` | 速度与加速度上限 |
| 规划 | `planning/conf/planner.pb.txt` | 容忍度、膨胀、允许未知 |


这条现状带出两个可验证的判断：

第一，`goal_heading_tolerance_radians` 传任何值都不会改变行为。即使把它接进 goal，默认树也把
`goal_reached_yaw_tol` 写死为 `3.15`（约等于 $\pi$，等于不判朝向）——两处都要改才会生效。

第二，`maximum_linear_speed` 同理不生效。想让某个目标跑慢些，当前只能改控制器配置或换一个规划器/
控制器 id，不能靠请求参数。这是后续要补的一处能力缺口。

两个 trait 的差异只在 server 名与 goal 类型，参数处理完全一致。

## 使用指南

单点导航：

```bash
grpcurl -plaintext -d '{"goal_id": "g-001",
  "waypoints": [{"pose": {"position": {"x": 3.0, "y": 1.0}}}],
  "options": {"maximum_linear_speed": 0.4}}' \
  localhost:5005 automsgs.rpcs.navigation.NavigationService/Navigate
```

多点导航只改列表长度：

```bash
-d '{"waypoints": [{"pose": {"position": {"x": 2, "y": 0}}},
                   {"pose": {"position": {"x": 2, "y": 3}}},
                   {"pose": {"position": {"x": 6, "y": 3}}}]}'
```

换目标的标准三步，顺序不能省：

```text
1. Cancel          释放槽位
2. GetStatus       确认 state 回到 IDLE
3. Navigate        下发新目标
```

跳过第 2 步在多数情况下也能成功（`Cancel` 会等排空），但在网络抖动时可能撞上
`NAVIGATION_BUSY`。显式确认一次成本很低。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 请求被拒且无原因 | `waypoints` 为空 | 至少给一个点 |
| `NAVIGATION_BUSY`（105） | 上个目标在 ARRIVED/PAUSED | 先 `Cancel` |
| detail 为 `… action server is not ready` | 任务进程或树未加载 | 查 task 节点与 `navigate_to_pose.xml` |
| 进度一直停在 0 | 控制器未开始 | 看 `/cmd_vel` 是否有输出 |
| 到点后不释放槽位 | ARRIVED 仍持有目标 | 属设计，用 `Cancel` 释放 |
| 传了 `options` 不生效 | 桥接未转发这些字段 | 改服务端配置；见「参数」一节的现状说明 |
| 多点导航中间点被跳过 | 规划器判断该点已通过 | 属预期，`RemovePassedGoals` 会剪枝 |

## 小结

导航命令的核心是一个分派：`waypoints` 长度决定走 `/navigate_to_pose` 还是
`/navigate_through_poses`。请求里的 `NavigateOptions` 目前不被转发，有效参数来自树与三份配置。
进度优先用 `remaining_distance_meters`，没有时才退到索引比例。换目标前先 `Cancel`，因为
ARRIVED 仍持有槽位。

## 延伸阅读

- 流的通用语义与关流规则：[流式接口](05_stream_api.md)
- 单点导航树的实际结构：[单点导航树](../../16_Navigator/04_navigate_to_pose.md)
- 状态码全表：[公共类型](03_common_types.md)
- 命令的准入：[双队列与准入](../grpc/02_dual_queue.md)
