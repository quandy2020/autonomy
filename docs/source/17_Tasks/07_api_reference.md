# 任务接口参考

写客户端只需要四样东西：`Status` 怎么判、`NavigateRequest` 有哪些字段、八个状态各是什么、
错误码落在哪一段。字段定义在 `automsgs/proto/rpcs/*.proto`，状态码在
`automsgs/proto/msgs/status_msgs/status_msgs.proto`。

![导航状态机与状态码分带](images/fig_task_api.png)

左图是 `NavigationState` 的八个值及合法迁移，注意 `ARRIVED` 之后流还开着；右图是状态码的分带，
RPC 只返回「细码」，细粒度诊断码不出现对外接口上。

## 统一返回

每个方法都返回同一个结构：

```protobuf
message Status {
  automsgs.msgs.status_msgs.StatusCode code = 1;
  string message = 2;
}
```

| 码 | 值 | 含义 |
|---|---|---|
| `OK` | 0 | 成功，唯一的成功值 |
| `UNKNOWN` | 1 | 未设置或无法归类 |
| `INVALID_ARGUMENT` | 2 | 请求字段不合法 |
| `UNAVAILABLE` | 3 | 目标服务没起 |
| `DEADLINE_EXCEEDED` | 4 | 超时 |
| `ABORTED` | 5 | 被更高优先级打断 |
| `INTERNAL` | 6 | 内部错误 |
| `NOT_FOUND` | 7 | 目标 id 不存在 |
| `ALREADY_EXISTS` | 8 | 重复创建 |
| `PERMISSION_DENIED` | 9 | 权限不足 |

判成功只认 `code == 0`。`message` 是给人看的，不要拿它做分支——文案会变，码不会。

## Navigate 请求

| 字段 | 类型 | 说明 | 空/零值时 |
|---|---|---|---|
| `header` | `std_msgs.Header` | 位姿坐标系与时间 | 用发起时刻与默认 frame |
| `goal_id` | `string` | 任务标识 | 服务端生成；后续 `Pause` 等可省略 |
| `waypoints` | `repeated PoseStamped` | 有序航点，**不可为空** | 直接拒绝 |
| `options.maximum_linear_speed` | `optional float` | 线速度上限，m/s | 用控制器配置 |
| `options.goal_position_tolerance_meters` | `optional float` | 到点位置容差 | 用检查器配置（0.20） |
| `options.goal_heading_tolerance_radians` | `optional float` | 到点朝向容差 | 用检查器配置 |
| `options.maximum_angular_speed` | `optional float` | 角速度上限，rad/s | 用控制器配置 |
| `options.timeout_seconds` | `optional float` | 写进 goal 的 `timeout_sec`：**点到点导航不读，覆盖任务按它计时** | 点到点设多少都不会超时，需自己在上层计时 |

`waypoints` 长度决定语义：1 个点是单点导航，N 个点是多点导航，**中间航点只推进
`waypoint_index`，不判定到达**，到达只发生在最后一个点。

## Navigate 响应

同一个 message 既做流元素，也做 `GetStatus` 的快照：

| 字段 | 类型 | 说明 |
|---|---|---|
| `status` | `common.Status` | 本帧的状态码 |
| `state` | `NavigationState` | 八个状态之一 |
| `goal_id` | `string` | 与请求对应 |
| `current_pose` | `PoseStamped` | 规划/执行用的当前位姿 |
| `remaining_distance_meters` | `optional float` | 剩余距离 |
| `estimated_time_remaining_seconds` | `optional float` | 预计剩余时间 |
| `waypoint_index` | `int32` | 当前目标航点序号 |
| `number_of_waypoints` | `int32` | 总航点数 |

后两项是判断「多点导航走到第几段」的唯一依据，不要用剩余距离反推。

## 八个状态

| 值 | 名称 | 含义 |
|---|---|---|
| 0 | `NAVIGATION_STATE_UNKNOWN` | 未初始化 |
| 1 | `NAVIGATION_STATE_IDLE` | 空闲，可接单 |
| 2 | `NAVIGATION_STATE_PLANNING` | 规划中 |
| 3 | `NAVIGATION_STATE_RUNNING` | 执行中 |
| 4 | `NAVIGATION_STATE_PAUSED` | 已暂停，槽位仍持有 |
| 5 | `NAVIGATION_STATE_ARRIVED` | 已到达，**流不关闭** |
| 6 | `NAVIGATION_STATE_FAILED` | 失败，流关闭 |
| 7 | `NAVIGATION_STATE_CANCELLED` | 已取消，流关闭 |

「持有槽位」的状态是 `PLANNING` / `RUNNING` / `PAUSED` / `ARRIVED` 四个：到点没取消时，新任务
会被判忙（`NAVIGATION_BUSY = 105`）。这是多点任务与连续调度最容易踩的地方。

## 生命周期方法

| 方法 | 请求 | 返回 | 语义 |
|---|---|---|---|
| `Pause` | `GoalRequest` | `Status` | 暂停，保留进度 |
| `Resume` | `GoalRequest` | `Status` | 从暂停处继续 |
| `Replan` | `GoalRequest` | `Status` | 保留目标，重算路径（仅导航有）；**无处理器，未实现** |
| `Cancel` | `GoalRequest` | `Status` | 释放槽位与运动所有权 |
| `GetStatus` | 空 | `NavigateResponse` | 只回答「在跑还是空闲」，见下节 |

`GoalRequest` 只有一个 `goal_id`：**留空表示「当前目标」**。取消的返回值只有状态码，取消是否
真的生效要看流上的终止帧或下一次 `GetStatus`。

### GetStatus 只分两态

桥接层的 `NavigationGetStatusBuilder` 是这样填的：

```cpp
*response.mutable_status() = OkStatus();
response.set_state(context->navigator().IsNavigating()
    ? NAVIGATION_STATE_RUNNING : NAVIGATION_STATE_IDLE);
```

所以它能回答「有没有在跑」，不能回答「暂停了还是到了还是失败了」：

| 会话状态 | 流上的 `state` | `GetStatus` 报的 `state` |
|---|---|---|
| 执行中 | `RUNNING` | `RUNNING` |
| 已暂停 | `PAUSED` | `RUNNING`（会话仍 active） |
| 已到达 | `ARRIVED` | `IDLE` 或 `RUNNING` |
| 失败 / 取消 | `FAILED` / `CANCELLED` | `IDLE` |

真值只在流里。若客户端必须区分这四种，要么保持流开着读终止帧，要么另建一条状态通道；不要指望
`GetStatus`。充电服务的 `ActiveStatus` 同理（只区分 `RETURNING` 与 `IDLE`），探索的
`GetSnapshot` 例外——它返回最近一帧流式响应的完整快照。

## 五个命令类服务

| 服务 | 流式入口 | 状态枚举 | 状态数 |
|---|---|---|---|
| `NavigationService` | `Navigate` | `NavigationState` | 8 |
| `ChargeService` | `Return` / `Leave` | `ChargeState` | 10 |
| `FollowService` | `Follow` | `FollowState` | 8 |
| `ExplorationService` | `Explore` | `ExplorationState` | 8 |
| `TeleopService` | `Velocity`（双向）/ `DriveOnHeading` / `BackUp` / `Spin` | `TeleopState` | 9 |
| `VoiceService` | `Execute` | `VoiceState` | 7 |

骨架相同：一个流式入口 + `Pause` / `Resume` / `Cancel` / `GetStatus`。差异在额外方法：
导航独有 `Replan`（当前无处理器，调用返回 `UNIMPLEMENTED`），探索独有 `SetArea` / `SaveMap`，充电是两个方向相反的流式入口。

## 错误码

| 段 | 用途 | 例子 |
|---|---|---|
| 2 – 9 | 通用 | `INVALID_ARGUMENT`、`DEADLINE_EXCEEDED` |
| 100 – 105 | 导航 | `NAVIGATION_BUSY`(105)、`NAVIGATION_NO_PATH`(104)、`NAVIGATION_TIMEOUT`(102) |
| 500 – 512 | 回充 | `CHARGING_BUSY`(504)、`CHARGING_FAILED_TO_CHARGE`(512) |
| 1000+ / 7000+ | **内部**细码 | 只写 `StatusPb`，不出现在 RPC `Status` |

区间是刻意分带的：客户端可以先按百位归类（100 多就是导航问题），再看具体码。

## 调用示例

```bash
autonomy.bridge call NavigationService/Navigate \
  -d '{"goal_id":"g1","waypoints":[{"header":{"frame_id":"map"},
       "pose":{"position":{"x":3.0,"y":1.0},"orientation":{"w":1.0}}}]}' \
  --target 127.0.0.1:5005

autonomy.bridge call NavigationService/GetStatus -d '{}'
autonomy.bridge call NavigationService/Cancel -d '{"goal_id":"g1"}'
```

`Navigate` 是服务端流，命令行会持续打印直到流关闭；脚本里用 `GetStatus` 轮询比解析流更省事。

## 常见误用

| 误用 | 后果 |
|---|---|
| 只看 `status` 不看 `state` | `ARRIVED` 的帧也是 `OK`，误判成功 |
| 把 `ARRIVED` 当结束并立刻发新目标 | 收到 105 忙，因为槽位还没释放 |
| 用 `GetStatus` 判断是否暂停或到达 | 它只报 `RUNNING` / `IDLE`，另两种看不到 |
| 用 `message` 文案分支 | 文案改动即失效 |
| 空 `waypoints` 想「先建后填」 | 回一帧 `INVALID_ARGUMENT` + `FAILED`，不建流 |
| 拿细码当 RPC 码比对 | 永远不相等 |

## 小结

接口面只有三样东西要记：`Status.code` 只认 0，`waypoints` 决定单点还是多点，`ARRIVED` 不释放
槽位。状态码按百位分带，细码不下发。

## 延伸阅读

- 服务清单与调用形态： [服务概述、流式接口](../15_Bridge/rpcs/02_service_overview.md)
- 状态机与互斥：[执行模式](06_execution_modes.md)
- 桥接客户端： [连接指南](../15_Bridge/rpcs/01_connection_guide.md)

接下来读：[多传感器室内探索任务](08_multisensor_exploration.md)。
