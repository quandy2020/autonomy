# 服务概述

对外接口面是十个域服务、七十四个 RPC：六十三个一元调用，十个服务端流，一个双向流。本页给出
完整清单、每个服务的调用类型拆分，以及五个命令类服务共用的形状——后一点决定了客户端该怎么写。

## 问题与适用场景

平台侧要写客户端，必须先回答两个问题：这次交互是「一次问答」还是「持续过程」，以及过程被打断
后怎么恢复。把接口按调用类型（一元 / 服务端流 / 双向流）与语义（命令 / 查询）两个维度归类，
就能在不读实现的情况下判断该用哪种写法。

![接口面按调用形态拆分：一元、服务端流、双向流](../images/fig_rpc_surface.png)

| 需求 | 用什么 | 理由 |
|---|---|---|
| 下发一个导航任务并看进度 | `Navigate`（服务端流） | 进度需要持续推送 |
| 查当前在跑什么 | `SystemService/GetActiveGoal` | 一元快照 |
| 键盘遥控 | `TeleopService/Velocity`（双向流） | 指令本身就是连续流 |
| 管理地图库 | `MapService` 全一元 | 增删改查无过程 |
| 断流后看还在不在跑 | 导航 / 回充的 `GetStatus` | 只分「在跑 / 空闲」两态 |

## 服务清单

`automsgs/proto/rpcs/` 下十个服务文件加一个公共类型文件（`common.proto` 不定义服务）：

| 服务 | 定义 | RPC 数 | 已注册 | 一元 / 服务端流 / 双向流 |
|---|---|---|---|---|
| `SystemService` | `system.proto` | 17 | 17 | 17 / 0 / 0 |
| `MapService` | `mapping.proto` | 10 | 10 | 10 / 0 / 0 |
| `SensorService` | `sensor.proto` | 9 | 9 | 8 / 1 / 0 |
| `TeleopService` | `teleop.proto` | 8 | 8 | 4 / 3 / 1 |
| `ExplorationService` | `exploration.proto` | 7 | 7 | 6 / 1 / 0 |
| `NavigationService` | `navigation.proto` | 6 | 5 | 5 / 1 / 0 |
| `ChargeService` | `charge.proto` | 6 | 6 | 4 / 2 / 0 |
| `FollowService` | `follow.proto` | 5 | 5 | 4 / 1 / 0 |
| `LocalizationService` | `localization.proto` | 3 | 3 | 3 / 0 / 0 |
| `VoiceService` | `voice.proto` | 3 | 1 | 2 / 1 / 0 |

合计 74 个 RPC，按形态分：**63 个一元 + 10 个服务端流 + 1 个双向流**，没有客户端流。三个服务
（System、Map、Localization）完全没有流式方法，是纯查询与管理面；其余七个各有一个「Start 型」
的流式入口，其中 `TeleopService` 同时是唯一带双向流的服务。

:::{note}
**表里的形态列按 `automsgs/proto/rpcs/*.proto` 逐条统计。** System 17 条全为一元，Map 10 条全为一元，
Sensor 9 条里 1 条服务端流，Teleop 8 条里 3 条服务端流加 1 条双向流（因此 4 条一元）。

**IDL 声明数与可调用方法数不同。** `grpc/server.cpp` 的 `RegisterHandlers<…>` 只展开 71 个处理器，
proto 里的 74 条 `rpc` 有 3 条没有实现：`NavigationService.Replan`、`VoiceService.Cancel`、
`VoiceService.GetStatus`。调用它们得到 `UNIMPLEMENTED`，清单见
[异步 gRPC 框架](../grpc/01_overview.md)的「声明了但没有处理器」一节；本页表格按 IDL 统计，
不代表这三条可用。

**「已注册」列的由来。** `RegisterHandlers<…>` 收到 71 个处理器类型：59 条是 handler 头文件里
显式写出的 `MethodPath` 字符串，另外 12 条由 `BRIDGE_LIFECYCLE` 宏展开——回充、探索、跟随、导航
四处各一次，每次生成 Cancel / Pause / Resume 三条：

$$
\text{registered}=59+4\times3=71
$$

这四个服务的生命周期路径在源码里没有字面量，按字符串扫描 handler 目录会把这 12 条误判成
「未注册」，实际宏在编译期就把路径拼进了签名。核对时应以 `grpc/server.cpp` 的模板实参为准。
:::

## 命令类服务的统一形状

导航、探索、跟随、遥控、充电这五个服务的骨架是同一个：一个流式的 Start，加上 Pause / Resume /
Cancel / GetStatus 四个一元方法。

$$
\text{命令服务}=\bigl[\ \text{Start}^{(\text{stream})},\ \text{Pause},\ \text{Resume},\ \text{Cancel},\ \text{GetStatus}\ \bigr]
$$

| 方法 | 语义 | 没有它会怎样 |
|---|---|---|
| Start | 下发目标并持续推事件 | 无法知道进度 |
| Pause | 暂停但保留进度 | 只能取消重来 |
| Resume | 从暂停处继续 | 同上 |
| Cancel | 释放独占槽与运动所有权 | 控制器被永久占用 |
| GetStatus | 取快照 | 断流后无法对齐 |

四个生命周期方法都是**一元**而不是流，因为它们只需要一次确认。`Cancel` 的返回值是
`automsgs.rpcs.common.Status`，反映的是「取消请求是否被接受」，任务真正停下要靠随后的
`GetStatus` 或流上的终止帧确认——这一点与动作的取消语义一致。

差异化只有两处：导航多一个 `Replan`（重规划但保持目标不变），探索多 `SetArea` 与 `SaveMap`。
其余方法名与签名完全一致，因此客户端可以写一套通用封装。

## 流的三条规则

导航的 proto 注释把流语义写得最完整，其它服务沿用同一套：

1. **`ARRIVED` 不关闭流。** 到达只是状态，客户端可以继续观察，直到主动 `Cancel` 或断开连接。
2. **终止帧关闭流。** `FAILED`、`CANCELLED`、拒绝帧会结束流，客户端应把这些当作终态。
3. **同一时刻只有一个目标。** 有活动目标时再发 Start 返回 `NAVIGATION_BUSY`（105）。

$$
\text{stream\_open}\iff \neg\bigl(\text{FAILED}\vee\text{CANCELLED}\vee\text{rejected}\bigr)\ \wedge\ \text{client\_connected}
$$

与第 1 条配套的还有一条状态细节：目标在 `PLANNING`、`RUNNING`、`PAUSED`、`ARRIVED` 四个状态下
都算「仍被持有」。也就是说到达之后独占槽没有释放，必须 `Cancel` 才能让位给下一个任务。
第 1 条最容易被误读：把「流没断」当成「任务还没完成」，会让客户端一直等；把「收到 ARRIVED」
当成「可以关闭」则丢失了随后可能的修正。正确做法是以状态码判断完成，以流是否关闭判断通道健康。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[gRPC 客户端] --> B[Start RPC]
  B --> C[TaskMuxer 独占槽]
  C --> D[域 stub]
  D --> E[autolink action]
  E --> F[反馈]
  F --> G[流上的响应帧]
  G --> A
  H[Pause/Resume/Cancel] --> I[GoalChannelCommandStub]
  I --> D

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B entry
  class C,D,H process
  class F,G,I data
  class A,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

所有命令类服务都走同一个 `GoalChannelStub` 基类，它做三件事：把流绑定到会话、按 `IsActive()`
过滤反馈、在终止帧时清会话并释放槽位。Pause / Resume / Cancel 走另一条支路
`GoalChannelCommandStub::WriteCommand`，直接把命令写到域通道上。

## 影响调用的设置

接口面本身没有参数，但三类设置影响调用能否成功：

| 设置 | 位置 | 影响 |
|---|---|---|
| 能力声明 | `capabilities_options` | 未声明的域不对外暴露 |
| 独占槽 | `TaskMuxer` | 同时只允许一个 Start 型任务 |
| 急停 | `SystemService/EmergencyStop` | 锁存期间所有 Start 返回失败 |
| 元数据要求 | `require_robot_id_metadata` | 打开后缺 `robot_id` 的请求全拒 |

能力声明用的是 `optional bool`，未设置等于启用。因此「服务明明实现了但平台不显示」通常是
在 `capabilities` 里显式写了 `false`；反过来「平台以为支持但调用失败」则是忘了声明不支持。

## 使用指南

确认某个服务是否注册，用反射（需先打开 `enable_server_reflection`）：

```bash
grpcurl -plaintext localhost:5005 list \
  | grep -i service
```

一次完整的导航调用包含三段：Start 拿流、生命周期控制、快照对齐。

```bash
grpcurl -plaintext -d '{"waypoints": [{"pose": {"position": {"x": 3.0, "y": 1.0}}}]}' \
  localhost:5005 automsgs.rpcs.navigation.NavigationService/Navigate
grpcurl -plaintext -d '{}' localhost:5005 \
  automsgs.rpcs.navigation.NavigationService/Pause
grpcurl -plaintext -d '{}' localhost:5005 \
  automsgs.rpcs.navigation.NavigationService/GetStatus
```

`waypoints` 长度为 1 时是单点导航，大于 1 时是依次导航——中间点只推进 `waypoint_index`，只有
最后一个点上报 `ARRIVED`。这是导航服务与「多次调用单点导航」的本质区别。

文档与 proto 可能不同步，仓库提供一个对照脚本：

```bash
python3 docs/scripts/check_bridge_rpc_docs.py
```

它检查文档里提到的服务与方法是否在 proto 中存在。改接口后应重新运行，否则文档会先于实现
漂移。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 服务名找不到 | 包路径写错 | 按定义文件核对，注意是 `automsgs.rpcs.<域>` |
| `NAVIGATION_BUSY`（105） | 已有活动目标 | 先 `Cancel` 再发 |
| 调用返回 OK 但无进度 | 只读了传输状态 | 检查响应帧里的业务状态 |
| 收到 `ARRIVED` 后流未断 | 属设计 | 用 `Cancel` 结束，或保持观察 |
| 断流后状态不明 | 未用 `GetStatus` 对齐 | 流断开后先取快照 |
| 急停后所有 Start 失败 | estop 锁存未解 | 调 `ClearEmergencyStop` |
| 平台看不到服务 | 能力被显式关闭 | 检查 `capabilities` |

## 小结

十个服务、七十四个 RPC 中只有十一个流式方法，且集中在「Start 型」入口上。五个命令类服务共用
「一条流 + 四个一元生命周期」的形状，客户端可以写一套封装。用得最多的三个判断是：`ARRIVED`
不关流、终止帧才关流、同一时刻只有一个目标。

## 延伸阅读

- 流式接口的细节：[流式接口](05_stream_api.md)
- 公共类型与状态码：[公共类型](03_common_types.md)
- 命令如何过五道闸：[双队列与准入](../grpc/02_dual_queue.md)
- 接入与验证：[接入与验证](01_connection_guide.md)
