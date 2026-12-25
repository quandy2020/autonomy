# 遥控服务

遥控是唯一允许「绕过规划直接驱动底盘」的入口。它有两条路径：连续的 `Velocity` 双向流，与三个
相对小动作（`DriveOnHeading` / `BackUp` / `Spin`）。两条路径共用一套准入与生命周期，差别只在
有没有终点。

## 问题与适用场景

人工接管要满足两个互相矛盾的要求：响应要快（按下就动），失效要停（松手或断网必须停）。双向流
解决前者——指令随发随到；看门狗解决后者——超时没有新指令就自动停。相对小动作是另一种需求：
「后退 0.3 米」这种一次性指令，用流不划算，但需要知道有没有走到。

| 场景 | 用什么 | 理由 |
|---|---|---|
| 手柄或键盘实时遥控 | `Velocity` 双向流 | 帧率即控制频率 |
| 精确挪车、脱困 | `BackUp` / `DriveOnHeading` | 有明确终点与容差 |
| 原地调头 | `Spin` | 只关心角度 |
| 网络不稳定 | 仍用 `Velocity`，但必须设看门狗 | 断流时自动停 |
| 需要碰撞保护 | 默认开启，除非显式关闭 | 遥控最容易撞 |

![两条路径与拒绝码：流与相对动作共用准入，拒绝发生在下发之前](../images/fig_teleop_paths.png)

## 两条路径

`Velocity` 是三段协议：

$$
\text{START}\ \rightarrow\ \text{TWIST}^{\times N}\ \rightarrow\ \text{STOP}
$$

`VelocityCommand` 枚举只有这四个值（含 `UNKNOWN`），没有 Pause。连续遥控里「不发 TWIST」
就等于停，额外加一个 Pause 只会让状态机变复杂。三个相对动作才有 `TELEOP_STATE_PAUSED`（8），
且注释明确写了「PAUSED 不关流」。

| 动作 | 关键字段 | 成功判定 |
|---|---|---|
| `DriveOnHeading` | `distance_meters`（建议 ≥ 0） | `position_tolerance_meters` |
| `BackUp` | `distance_meters`（必须 > 0） | 同上 |
| `Spin` | 相对偏航 | `yaw_tolerance_radians` |

`BackUp` 的距离约束是硬要求（必须为正），倒车请用它而不是给 `DriveOnHeading` 传负数——后者
的注释写的是「prefer ≥ 0」，负值行为由实现决定。

## 看门狗

双向流唯一的兜底是看门狗，判定式很直接：

$$
\text{auto\_stop}\iff t-t_{\text{last TWIST}}>t_{\text{watchdog}}
$$

`watchdog_timeout_seconds` 未设时用实现默认值。触发后状态落在 `TELEOP_STATE_TIMEOUT`（3），
不是 `FAILED`。这个区分有实际意义：`TIMEOUT` 是「你没发指令」，`FAILED` 是「发了但执行不了
（碰撞、硬件、内部错误）」，运维排查方向完全不同。

没有看门狗会怎样：客户端崩溃后底盘保持最后一条速度指令继续走，直到撞上东西。这是遥控场景
最危险的一类失效，也是双向流必须配超时的原因。

## 拒绝码

九个状态之外，拒绝通过 `Status.code` 表达。四条与遥控相关：

| 码 | 值 | 触发条件 | 客户端动作 |
|---|---|---|---|
| `TELEOP_BUSY` | 1200 | 已有活动遥控目标 | 先 `STOP` 或 `Cancel` |
| `TELEOP_COLLISION` | 1204 | 碰撞校验拦截，状态落 `FAILED` | 人工确认环境 |
| `TELEOP_NOT_READY` | 1205 | 底盘或定位未就绪 | 查对应模块 |
| `SYSTEM_ESTOP` | 2001 | 急停锁存 | `ClearEmergencyStop` |

`TELEOP_BUSY` 的 1200 与导航的 105（`NAVIGATION_BUSY`）属于不同的码段：每个域有自己的
「忙」码，不是一个全局码。客户端按域判断，不要写死一个数值。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[Velocity START] --> B[TaskMuxer TryAcquire TELEOP]
  B -->|busy| Z[TELEOP_BUSY 1200]
  B -->|ok| C[行动作服务端]
  C --> D[TWIST 帧]
  D --> E{看门狗}
  E -->|超时| F[TIMEOUT + 自动零速]
  D --> G[STOP 或 Cancel]
  G --> H[释放槽位]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,Z,C,F,G,H process
  class D data
  class E decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方法 | 模式 | 说明 |
|---|---|---|
| `Velocity` | 双向流 | 连续遥控，三段协议 |
| `DriveOnHeading` / `BackUp` / `Spin` | 服务端流 | 相对动作，有终点 |
| `Pause` / `Resume` | 一元 | 仅相对动作有效 |
| `Cancel` / `GetStatus` | 一元 | `goal_id` 留空表示当前目标 |

`GoalRequest` 的「留空等于当前」对遥控同样成立，且连续会话与相对动作都能命中——所以同一时刻
只能有一个遥控目标这条约束是必须的，否则「当前」会有歧义。

## 参数

`VelocityOptions`：

| 字段 | 类型 | 作用 | 不设的后果 |
|---|---|---|---|
| `maximum_linear_speed` | optional float | 线速度上限，m/s | 用实现默认，可能高于现场允许值 |
| `maximum_angular_speed` | optional float | 角速度上限，rad/s | 同上 |
| `watchdog_timeout_seconds` | optional float | 无 TWIST 自动停 | 用默认；过大时断网后仍在动 |
| `disable_collision_checks` | bool | 关闭碰撞校验 | 默认 false，即开启校验 |

`RelativeOptions` 在此基础上多三个：`timeout_seconds`（整体超时）、`position_tolerance_meters`、
`yaw_tolerance_radians`。三者都是 `optional`——「未设」与「设为 0」语义不同，用 proto3 普通标量
会把 0 当成「容差 0」，任务永远判不成功。

`disable_collision_checks` 是一处需要明确告知的安全开关。它在遥控里的默认值是 `false`（校验
开启），而行为树里的同名端口在恢复动作上只作 XML 兼容、并不生效——两处同名不同义，不能互相
推断。

## 使用指南

相对动作可以直接用 `grpcurl` 读流：

```bash
grpcurl -plaintext -d '{"distance_meters": 0.3,
  "options": {"maximum_linear_speed": 0.15}}' \
  localhost:5005 automsgs.rpcs.teleop.TeleopService/BackUp
```

连续遥控需要按周期写帧的客户端，典型顺序：

```text
1. START（带 goal_id 与 options）
2. 每 20~50 ms 一帧 TWIST，直到操作员松手
3. STOP（或断网由看门狗兜底）
```

结束遥控的两种正确方式：主动 `STOP`，或 `Cancel`。只关客户端连接不算结束——服务端会等到看门狗
超时才停，中间这段时间底盘仍在执行最后一条速度。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `TELEOP_BUSY`（1200） | 上一个遥控目标没停 | 先 `STOP`，必要时 `Cancel` |
| 指令没反应 | 状态停在 `REJECTED` | 看 `Status.code`，多为未就绪 |
| 突然停下 | 看门狗触发，状态 `TIMEOUT` | 检查客户端是否按周期发帧 |
| 撞障碍前被拦 | `TELEOP_COLLISION` + `FAILED` | 属预期保护 |
| 松手后仍移动 | 未发 `STOP` 且看门狗过大 | 显式 `STOP`，并调小超时 |
| 相对动作永远不成功 | 容差传 0 | 让容差留空，用实现默认 |
| 倒车走反方向 | 用 `DriveOnHeading` 传了负值 | 改用 `BackUp` |

## 小结

遥控的两条路径解决两类需求：连续会话要快，靠看门狗兜底；相对动作要有终点，靠容差判定。
三处必须记住的细节是 `Velocity` 没有 Pause、看门狗的 `TIMEOUT` 与 `FAILED` 是两回事、
`disable_collision_checks` 在 RPC 里默认为 false（校验开启）。

## 延伸阅读

- 双向流的通用语义：[流式接口](05_stream_api.md)
- 状态码全表：[公共类型](03_common_types.md)
- 命令如何过五道闸：[双队列与准入](../grpc/02_dual_queue.md)
