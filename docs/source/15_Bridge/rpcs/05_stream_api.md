# 流式接口

七十四个 RPC 里只有十一个用流：十个服务端流、一个双向流。流用于「有过程」的操作，而「过程」
意味着三件事必须在协议里说清楚——进度怎么推、中断怎么表达、什么才算结束。本页按导航与遥控
两个真实定义展开。

## 问题与适用场景

一次导航跑几十秒，一元调用无法表达中间状态。最直接的办法是轮询 `GetStatus`，但轮询间隔决定了
延迟下限，且拿不到瞬时事件。服务端流让服务端主动推，代价是客户端必须持续读、必须处理「流断在
中间」的情况。

| 需求 | 用什么 | 理由 |
|---|---|---|
| 看导航进度 | `Navigate` 服务端流 | 进度与状态变化主动推 |
| 键盘控制底盘 | `Velocity` 双向流 | 指令本身就是连续流 |
| 短距离相对动作 | `DriveOnHeading` 等服务端流 | 有终点，需要进度 |
| 断流后对齐 | `GetStatus` 一元 | 快照不依赖流历史 |
| 一次性查询 | 一元 | 无过程 |

![流时间线与双向流协议](../images/fig_stream_modes.png)

## 服务端流：以 Navigate 为例

状态是八值的枚举，取值与语义如下：

| 状态 | 值 | 是否持有目标 |
|---|---|---|
| `NAVIGATION_STATE_UNKNOWN` | 0 | 否 |
| `NAVIGATION_STATE_IDLE` | 1 | 否 |
| `NAVIGATION_STATE_PLANNING` | 2 | 是 |
| `NAVIGATION_STATE_RUNNING` | 3 | 是 |
| `NAVIGATION_STATE_PAUSED` | 4 | 是 |
| `NAVIGATION_STATE_ARRIVED` | 5 | **是** |
| `NAVIGATION_STATE_FAILED` | 6 | 否 |
| `NAVIGATION_STATE_CANCELLED` | 7 | 否 |

第三列是这份定义里最容易被忽略的信息：proto 注释写的是「目标在 PLANNING / RUNNING / PAUSED /
ARRIVED 状态下被持有」。也就是说到达之后独占槽没有释放，下一个任务仍然会拿到
`NAVIGATION_BUSY`（105）。要换目标必须先 `Cancel`。

$$
\text{slot\_held}\iff \text{state}\in\{\text{PLANNING},\ \text{RUNNING},\ \text{PAUSED},\ \text{ARRIVED}\}
$$

流的关闭条件是「终止帧」，而不是「成功」：

$$
\text{close}\iff \text{FAILED}\vee\text{CANCELLED}\vee\text{rejected}\vee\text{client\_disconnect}
$$

这条规则让客户端可以「到达后继续观察」——例如检查是否稳定停住，或者在到达但未对齐时继续
微调。反过来，把 `ARRIVED` 当成结束去关闭流，会丢掉随后可能的修正帧。

### 单点与多点

`waypoints` 是一个非空的有序列表，长度为 1 时是单点导航：

| 长度 | 中间点行为 | 到达上报 |
|---|---|---|
| 1 | 无 | 该点到达即 `ARRIVED` |
| N > 1 | 只推进 `waypoint_index` | 最后一个点才 `ARRIVED` |

`NavigateResponse` 里有 `waypoint_index` 与 `number_of_waypoints` 两个字段，客户端据此算进度：

$$
\text{progress}\approx\frac{\text{waypoint\_index}}{\text{number\_of\_waypoints}}
$$

这个近似在最后一段最不准（最后一点可能很长），所以响应里还带了可选的
`remaining_distance_meters` 与 `estimated_time_remaining_seconds`；两者存在时应优先使用。

### 每目标选项

`NavigateOptions` 五个字段全部是 `optional`，含义是「不设即用实现默认值」：

| 字段 | 类型 | 作用 |
|---|---|---|
| `maximum_linear_speed` | optional float | 本目标的线速度上限，m/s |
| `goal_position_tolerance_meters` | optional float | 位置容差 |
| `goal_heading_tolerance_radians` | optional float | 朝向容差 |
| `maximum_angular_speed` | optional float | 角速度上限，rad/s |
| `timeout_seconds` | optional float | 整体超时；0 或未设表示默认 |

用 `optional` 而不是直接给默认值，是为了区分「我要 0.3 m/s」与「我没意见」。若用 proto3 普通
标量，填 0 会被当成「速度上限 0」，任务立刻卡死。

## 双向流：以 Teleop Velocity 为例

`Velocity` 是唯一一个双向流，它的协议是三段：

| 帧 | `VelocityCommand` | 必需字段 |
|---|---|---|
| 开始 | `VELOCITY_COMMAND_START` | `goal_id`、`options` |
| 持续 | `VELOCITY_COMMAND_TWIST` | `twist`（`TwistStamped`） |
| 结束 | `VELOCITY_COMMAND_STOP` | `goal_id` |

关键设计是**没有 Pause**。连续遥控暂停没有意义——不发 `TWIST` 就等于停，显式 `Pause` 只会增加
状态。相对目标（`DriveOnHeading` / `BackUp` / `Spin`）才有 `TELEOP_STATE_PAUSED`，且注释写明
「PAUSED 不关流」。

看门狗是双向流必须的兜底：

$$
\text{auto\_stop}\iff t-t_{\text{last TWIST}}>t_{\text{watchdog}}
$$

`watchdog_timeout_seconds` 未设时用实现默认值。没有它，客户端崩溃或网络中断会让底盘保持最后
一条速度指令继续走——这是遥控场景最危险的一类失效。

双向流用 9 个状态，比导航多出 `TELEOP_STATE_TIMEOUT`(3) 与 `TELEOP_STATE_REJECTED`(4)：

| 状态 | 值 | 含义 |
|---|---|---|
| `IDLE` | 1 | 无活动目标 |
| `ACTIVE` | 2 | 正在执行 |
| `TIMEOUT` | 3 | 看门狗触发 |
| `REJECTED` | 4 | 接受即被拒 |
| `SUCCEEDED` | 5 | 相对目标到达 |
| `CANCELLED` | 6 | 主动取消 |
| `FAILED` | 7 | 接受后失败（碰撞、硬件、内部错误） |
| `PAUSED` | 8 | 仅相对目标 |

`TIMEOUT` 与 `FAILED` 分开是有意义的：前者是「你没发指令」，后者是「发了但执行不了」，运维
排查方向完全不同。

## 数据流与接口

一条导航流的完整生命周期包括准入、反馈、到达保持与终止：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["客户端 Start"] --> B(["准入"])
  B -->|busy / estop| R["拒绝帧，关流"]
  B -->|通过| C["域 stub 发起 action"]
  C --> D["反馈帧：按状态更新"]
  D --> E(["状态判定"])
  E -->|PLANNING / RUNNING / PAUSED| D
  E -->|ARRIVED| F["ARRIVED 帧，流保持"]
  F -->|客户端 Cancel| G["终止帧，关流"]
  E -->|FAILED / CANCELLED| G
  C -.->|客户端断开| G

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C process
  class D,E,F,G data
  class R failure
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 组件 | 文件 | 作用 |
|---|---|---|
| `GoalChannelStub` | `grpc/clients/goal_channel_stub.hpp` | 流绑定、反馈过滤、终止清会话 |
| `GoalChannelCommandStub` | `grpc/clients/goal_channel_command_stub.hpp` | Pause / Resume / Cancel 写命令 |
| 域 handler | `grpc/handlers/rpc_*_handlers.hpp` | 每个服务一个 |

反馈过滤的条件是 `IsActive()`：会话结束后到达的迟到反馈不会再写入已关闭的流。终止帧同时做两件
事——清会话、释放独占槽，顺序不能反。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `watchdog_timeout_seconds` | optional float，`VelocityOptions`，未设置取实现默认 | 无 TWIST 自动停 | 过大时链路断了车还在动 |
| `disable_collision_checks` | bool，`VelocityOptions` / `RelativeOptions`，false | 关闭碰撞校验 | 遥控贴障碍时会撞 |
| `timeout_seconds` | optional float，`RelativeOptions` / `NavigateOptions`，未设置取实现默认 | 整体超时 | 0 表示不限，长任务可能永久挂住 |
| `position_tolerance_meters` | optional float，`RelativeOptions`，未设置取实现默认 | 相对位移容差 | 过大提前停，过小到不了 |
| `yaw_tolerance_radians` | optional float，`RelativeOptions`，未设置取实现默认 | 转向容差 | 同上 |
| `rate_limit_qps` | double，`grpc` 配置，注释值 50 | 每秒请求上限 | 流式方法按帧计，可能误伤 |

最后一行是流式接口与限流的冲突点：一个 `Velocity` 会话可能每 20 ms 发一帧，如果限流按「请求数」
计，正常遥控就会被打回。开启限流时应把 `rate_limit_qps` 按最高帧率估算，而不是按调用次数。

## 使用指南

服务端流用 `grpcurl` 直接读：

```bash
grpcurl -plaintext \
  -d '{"waypoints": [{"pose": {"position": {"x": 3.0, "y": 1.0}}}],
       "options": {"maximum_linear_speed": 0.4}}' \
  localhost:5005 automsgs.rpcs.navigation.NavigationService/Navigate
```

双向流需要能持续写 stdin 的客户端：`grpcurl` 的交互模式可以逐帧输入，但它不便于按固定周期发帧。
真正做遥控时应当用生成的 gRPC 客户端（C++ / Python 桩）按控制周期写 `TWIST`，这样看门狗才有意义。

客户端实现的三条硬要求：

```text
1. 读首帧再判定「是否被接受」，不能假设连上即开始
2. 用状态码判断完成，用流是否关闭判断通道健康
3. 断开不等于取消：重连前先 GetStatus，必要时 Cancel
```

第 3 条最危险。客户端断开后服务端可能仍在执行，重连时若直接发新目标会拿到 `BUSY`，正确做法是
先查快照再决定取消还是接续。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 拿到 `NAVIGATION_BUSY`(105) | 上一个目标仍在 ARRIVED/PAUSED | 先 `Cancel` |
| 拿到 `TELEOP_BUSY`(1200) | 有活动遥控目标 | 先 `STOP` 或 `Cancel` |
| 拿到 `SYSTEM_ESTOP`(2001) | 急停锁存 | `ClearEmergencyStop` |
| 拿到 `TELEOP_NOT_READY`(1205) | 底盘或定位未就绪 | 查对应模块状态 |
| 拿到 `TELEOP_COLLISION`(1204) 且状态侧 `FAILED` | 碰撞校验拦截 | 属预期，需人工确认环境 |
| 收到 `ARRIVED` 就关流 | 把成功当成终止 | 保留流或用 `Cancel` 释放槽 |
| 遥控断了车还在动 | 客户端崩溃 | 必须有看门狗；服务端侧同时校验心跳 |
| 限流把正常遥控打回 | 按调用数计而不是按帧数 | 按最高帧率设 `rate_limit_qps` |

## 小结

十一个流式方法的形状只有两种：服务端流（有终点、推进度）与双向流（无终点、推指令）。三处
必须记住的细节是 ARRIVED 不是终止且仍持有目标、双向流没有 Pause、看门狗是遥控的唯一兜底。
客户端的三条硬要求都围绕「断开不等于取消」这一个事实。

## 延伸阅读

- 全部服务与方法清单：[服务概述](02_service_overview.md)
- 状态码与公共类型：[公共类型](03_common_types.md)
- 命令的准入与独占：[双队列与准入](../grpc/02_dual_queue.md)
- 动作层的同类语义：[动作](../../03_Communication/05_action.md)
