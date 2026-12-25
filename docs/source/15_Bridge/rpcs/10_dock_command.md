# 回充服务

回充（`ChargeService`）负责两件事：自动回到充电桩，以及从桩上离开。它与导航共享控制面，但目标
来源不同——不是外部给的点，而是桩位配置；结束条件也不同——不是「到达」，而是「上电」。

## 问题与适用场景

回充看似就是「导航到桩」，实际多两个特殊点：一是末端要精确对位（厘米级），普通导航按
`xy_goal_tolerance = 0.15` 停下根本对不上；二是「到了」不等于「充上了」，中间还有一个
上电过程。接口因此把 `DOCKED_NOT_CHARGING` 与 `CHARGING` 分成两个状态。

| 场景 | 结论 | 理由 |
|---|---|---|
| 低电量自动回充 | `Return`，`station_id` 留空 | 用默认桩 |
| 多桩站点 | 必须给 `station_id` | 否则可能回到错误的桩 |
| 任务前离桩 | `Leave` | 独立的一次相对运动 |
| 观察是否充满 | 轮询 `GetStatus` | 充满不是流关闭条件 |
| 桩位被占 | `FAILED`，需人工介入 | 回充没有换路策略 |

## 状态机

十个状态，`Return` 与 `Leave` 各走一条链：

![回充状态机：IDLE 经对齐入桩到充电，失败回 IDLE 并报原因](../images/fig_charge_sm.png)

| 状态 | 值 | 说明 |
|---|---|---|
| `IDLE` | 1 | 无任务 |
| `RETURNING` | 2 | 驶向桩位 |
| `LEAVING` | 3 | 离桩中 |
| `DOCKED_NOT_CHARGING` | 4 | 已对位，未上电 |
| `CHARGING` | 5 | 正在充电 |
| `FULL` | 6 | 已充满 |
| `FAILED` | 7 | 失败（对位失败、桩位被占等） |
| `CANCELLED` | 8 | 已取消 |
| `PAUSED` | 9 | 暂停 |

`DOCKED_NOT_CHARGING` 单独存在，是为了区分「车到位了但电没通」和「电通了」。前者通常是接触不良
或桩位偏，后者才说明回充成功。只看「是否到达」会把这两种情况混为一谈。

## 流关闭与充满

关流条件与因果已在 proto 注释里写定：

> Stream closes on terminal Return/Leave states, Cancel, FAILED, or disconnect. PAUSED does not
> close the stream. Charge-to-full is observed via GetStatus, not as a stream-close condition.

$$
\text{close}\iff \text{terminal}(\text{Return}/\text{Leave})\vee\text{Cancel}\vee\text{FAILED}\vee\text{disconnect}
$$

实现上「终态」的定义以任务侧的 `DockStatus` 为准（`charge_stub.cpp` 的 `CheckChargingTerminalStatus`）：

| DockStatus | 映射到 ChargeState | 是否终态 |
|---|---|---|
| `SEARCHING` / `APPROACHING` / `DOCKING` | `RETURNING` | 否 |
| `CHARGING` | `CHARGING` | 否 |
| `UNDOCKING` | `LEAVING` | 否 |
| `SUCCEEDED` | `FULL` | 是 |
| `FAILED` | `FAILED` | 是 |
| `CANCELED` | `CANCELLED` | 是 |

因此 `DOCKED_NOT_CHARGING` 与 `CHARGING` 都不会关流：流一直开着，直到任务侧上报 `SUCCEEDED`（映射为 `FULL` 帧）、失败，或客户端主动 `Cancel`。

这条设计意味着：客户端不能用「流还在」判断「还在充」，必须读 `ChargeResponse` 里的
`state` 与 `battery_pct`。`ChargeResponse` 有九个字段，其中四个是回充特有的：

| 字段 | 类型 | 含义 |
|---|---|---|
| `progress` | float | 0..1 的任务进度，未知时为 0 |
| `station_id` | string | 本次使用的桩 |
| `battery_pct` | float | 0..100 |
| `active` | bool | 是否仍有活动会话 |

这里有一处命名与语义的错位，读代码时容易误解。桥接把 `DOCK_STATUS_SUCCEEDED` 映射成
`CHARGE_STATE_FULL`，所以**终态帧的 `state` 是 `FULL`**；但 proto 注释又说「充到满要靠
`GetStatus` 观察」。两者并存的实际含义是：`FULL` 这一帧代表「任务成功结束」，它并不等于
「电池充满」。真实电量与是否充够，要看 `ChargeResponse.battery_pct`（`GetStatus` 也能取到）。

把 `state == FULL` 当成「电池满」会带来一个具体后果：任务在「对位完成并上电」时就会报 `SUCCEEDED`，
此时 `battery_pct` 可能只有 30%。按电量做策略的平台必须读 `battery_pct`，按流程做策略的读 `state`。

`progress` 的注释写明了「unknown may be 0」——所以不能把 0 当成「没开始」。要判断进度，优先看
`state`。

## 独占槽与忙

持有规则与「是否终态」一致：`DOCKED_NOT_CHARGING` 与 `CHARGING` 期间槽位被持有，再发 `Return` 会拿到 busy。
一旦任务侧上报 `SUCCEEDED`（终态帧 state 为 `FULL`），槽位随会话一起释放，不需要额外 `Cancel`。这一点与导航不同：导航的 `ARRIVED` 不是终态，仍需 `Cancel`；回充的成功帧本身就是终态。

| 当前状态 | 再发 Return |
|---|---|
| `IDLE` | 接受 |
| `RETURNING` / `LEAVING` / `DOCKED` / `CHARGING` / `PAUSED` | `CHARGING_BUSY`（504） |
| `FULL` | 终态，槽位已释放，可接受 |
| `FAILED` / `CANCELLED` | 终态，可接受 |

这条行为是「充电一直充着，任务槽一直占着」的来源。设计上是有意的：充电期间不应允许另一个任务
把车开走。运维侧要理解的是，`FULL` 之后需要显式的收尾动作。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[Return] --> B[TaskMuxer TryAcquire DOCK]
  B -->|busy| Z[CHARGING_BUSY 504]
  B -->|ok| C[桥接映射 DOCK_CMD_START]
  C --> D[回充任务]
  D --> E[RETURNING → DOCKED]
  E --> F[CHARGING → FULL]
  F --> G[Cancel]
  G --> H[释放槽位]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C entry
  class A,B,Z,D,E,F,G,H process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方法 | 模式 | 桥接映射 |
|---|---|---|
| `Return` | 服务端流 | `DOCK_CMD_START` |
| `Leave` | 服务端流 | `DOCK_CMD_UNDOCK` |
| `Pause` / `Resume` / `Cancel` | 一元 | 同名命令 |
| `GetStatus` | 一元 | 直接读快照 |

桥接把两个流式方法映射到两个不同的底盘命令，避免了「用同一个命令加参数区分方向」的写法。

## 参数

`ReturnRequest` 只有三个字段：`header`、`station_id`（空 = 默认桩）、`goal_id`。`LeaveRequest`
两个：`header`、`goal_id`。整个服务没有可调的超时或容差参数——它们全部来自任务侧配置：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `controller_frequency` | double，`charging.pb.txt` 50.0 | 回充控制频率，Hz | 过低时对位抖动，过高时底盘跟不上 |
| `dock_approach_timeout` | double，30.0 | 接近桩的超时，秒 | 过短在需要反复微调时提前失败 |
| `wait_charge_timeout` | double，5.0 | 等待充电信号，秒 | 过短时桩还没建立电流就判失败 |
| `undock_linear_tolerance` | double，0.05 | 离桩位移容差，米 | 过大时未完全脱离就报成功 |
| `undock_angular_tolerance` | double，0.05 | 离桩角度容差，弧度 | 过大时车头还朝着桩 |
| `max_retries` | int32，3 | 对位重试次数 | 过大时在同一个桩前反复撞 |
| `dock_prestaging_tolerance` | double，0.5 | 预对位容差，米 | 过小时两段式退化成一段，耗时上升 |
| `docking_threshold` | double，`plugins.simple` 0.05 | 对位完成阈值，米 | 过小永远判不到完成 |

三处数量级值得对照：`docking_threshold` 是 5 厘米，比导航的 20 厘米严格四倍；
`dock_prestaging_tolerance` 0.5 米是「先大致到位再精对」的两段式；`dock_approach_timeout` 30 秒
远长于普通导航的单次规划预算，因为精对位需要反复微调。

## 使用指南

```bash
grpcurl -plaintext -d '{"station_id": "dock-02", "goal_id": "c-001"}' \
  localhost:5005 automsgs.rpcs.charge.ChargeService/Return
```

回充的标准收尾流程不能省：

```text
1. Return 读流，直到 state = CHARGING
2. 轮询 GetStatus 观察 battery_pct 与 state
3. 读终态帧（state = FULL）确认任务结束
4. 需要提前离开时 Cancel；正常结束时槽位已自动释放
```

第 3 步确认的是「任务做完了」，第 4 步才是「充够没充够」。两者是不同的问题，接口把它们分开表达。
「充到 80% 就够」这类策略留在上层。

若在第 1、2 步之间任务已判失败（例如桩位被占），记得 `Cancel` 让槽位尽快释放，不必等它自己超时。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `CHARGING_BUSY`（504） | 上一个回充未 `Cancel` | 先 `Cancel` |
| 一直停在 `RETURNING` | 桩位不可达或地图上没有桩 | 查桩位配置与代价地图 |
| 停在 `DOCKED_NOT_CHARGING` | 对位偏或接触不良 | 检查预对位容差与桩体 |
| `FAILED` 且桩位被占 | 另一台车占用 | 多桩时改 `station_id` |
| 充满后新任务仍忙 | 任务停在 `DOCKED` / `CHARGING` 未上报终态 | 查任务侧是否卡住，必要时 `Cancel` |
| `Leave` 后位置偏差大 | `undock_*_tolerance` 过小 | 放宽到 0.1 |
| 对位反复重试后失败 | `max_retries` 用完 | 属预期；需人工介入 |

## 小结

回充是一个专用导航加上电流程：十个状态里 `DOCKED_NOT_CHARGING` 与 `CHARGING` 必须分开看。
终态只有 `SUCCEEDED` / `FAILED` / `CANCELED`，成功帧的 state 是 `FULL`——它表示任务结束，不等于
电池充满，电量要读 `battery_pct`。参数全在任务侧，对位阈值 5 厘米比导航严格四倍。

## 延伸阅读

- 流与关流规则：[流式接口](05_stream_api.md)
- 导航命令的同类语义：[导航命令](07_navigation_command.md)
- 任务侧的互斥：[任务架构](../../17_Tasks/05_architecture.md)
