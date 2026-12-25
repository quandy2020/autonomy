# 处理器接口

默认行为：`automsgs` 声明 74 条 rpc，`grpc/server.cpp` 只注册 71 个处理器。没进注册表的方法不会
被创建，客户端调用得到 `UNIMPLEMENTED`。

本页范围：处理器长什么样、八个模板与十个宏怎么选、模板参数填错会怎样。注册表的顺序与漏注册的
排查见[处理器注册](07_handlers.md)，一次调用经过的校验与回写见 [RPC 生命周期](03_rpc_lifecycle.md)。

## 处理器就是签名加一层转发

处理器是 `RpcHandler<Signature>` 的子类。`Signature` 由 `DEFINE_HANDLER_SIGNATURE` 在编译期
生成，只装三样东西：

| 成员 | 作用 | 写错的后果 |
|---|---|---|
| `IncomingType` | 请求消息类型 | 与 proto 不一致时编译失败 |
| `OutgoingType` | 响应类型，流式方法写 `Stream<T>` | 写成非流类型时客户端收不到多帧 |
| `MethodName()` | gRPC 方法路径 | 路径拼错时服务起得来、调用返回 `UNIMPLEMENTED` |

双向流是唯一不能用模板表达的形状，`Velocity` 因此手写了签名：

```cpp
DEFINE_HANDLER_SIGNATURE(
    RpcTeleopVelocitySignature,
    autonomy::common::async_grpc::Stream<::automsgs::rpcs::teleop::VelocityRequest>,
    autonomy::common::async_grpc::Stream<::automsgs::rpcs::teleop::TeleopResponse>,
    "/automsgs.rpcs.teleop.TeleopService/Velocity")
```

处理器体只做三件事：从 `Context` 取域 stub、调 stub 的方法、把结果写回响应。它不持有通道，
也不缓存业务状态——状态在 `StateHub` 与各域 stub 里。

![十个宏的调用次数：62 次调用展开成注册表的 71 个处理器](../images/fig_handler_census.png)

## 八个模板

| 模板 | 请求到响应 | 用在哪类方法 | 实例数 |
|---|---|---|---|
| `StreamHandler` | 一次请求，多帧响应，谓词判终止 | Start 型流 | 8 |
| `GoalHandler` | `goal_id` 进，`Status` 出 | Cancel / Pause / Resume | 12 |
| `AckHandler` | 整条请求进，`Status` 出 | 确认型命令 | 2 |
| `UnaryHandler` | 请求进，响应出 | 单次查询 | 8 |
| `GetHandler` | 忽略请求体，返回快照 | 无参查询 | 7 |
| `StatusHandler` | 请求进，只回 `common.Status` | 只关心成败 | 5 |
| `WrapHandler` | `Status` 塞进响应的 `status` 字段 | 需要回执又要带载荷 | 3 |
| `BuildHandler` | 请求体不用，由构造器生成响应 | GetStatus 快照 | 3 |

71 个处理器里 48 个是模板展开，23 个是手写。手写集中在 `SystemService`：17 条 rpc 要读心跳、
健康、OTA 多个来源，一行宏装不下；导航的 `Navigate` 与传感器的 `Record` 也因为要管流会话而手写。

`BuildHandler` 的三个实例里有 2 个共用 `ActiveStatus` 构造器：它按 `stub.IsActive()` 同时填
`status`、`active`、`state` 三个字段，保证「在跑」与「空闲」两种快照形状一致。

## 十个宏

| 宏 | 展开成 | 调用次数 | 典型方法 |
|---|---|---|---|
| `BRIDGE_STREAM` | `StreamHandler` 特化 | 8 | `ChargeService/Return` |
| `BRIDGE_GOAL` | `GoalHandler` 特化 | 0 | 保留给单条生命周期方法 |
| `BRIDGE_LIFECYCLE` | 三条 `GoalHandler` | 4 | 回充、探索、跟随、导航 |
| `BRIDGE_ACK` | `AckHandler` 特化 | 2 | `ExplorationService/SetArea` |
| `BRIDGE_UNARY` | `UnaryHandler` 特化 | 8 | `MapService/GetMap` |
| `BRIDGE_GET` | `GetHandler` 特化 | 7 | `MapService/ListMaps` |
| `BRIDGE_STATUS` | `StatusHandler` 特化 | 5 | `MapService/DeleteMap` |
| `BRIDGE_WRAP` | `WrapHandler` 特化 | 3 | `SensorService/SaveParameters` |
| `BRIDGE_BUILD` | `BuildHandler` 特化 | 3 | `ChargeService/GetStatus` |
| `BRIDGE_DECL` | 手写类声明 | 22 | `SystemService/*` 全部 |

宏调用 62 次，加上 `LIFECYCLE` 的展开差额与一条不走宏的签名，正好对上注册表的 71：

$$
\text{handlers}=62-4+4\times3+1=71
$$

`BRIDGE_DECL` 只生成声明：`OnRequest` 的实现写在同名 `.cpp`（system、sensor、teleop），导航的
`Navigate` 则写成头文件下方的 `inline` 定义。其余宏当场生成 `using` 别名，没有额外源文件。新增方法时选错宏不会报错，只会让行为少一层——例如把该用 `WRAP` 的写成
`STATUS`，响应里的 `status` 字段永远为空。

## 模板参数

| 参数 | 取值 | 作用 | 填错的后果 |
|---|---|---|---|
| `MethodPath` | `/automsgs.rpcs.<域>.<服务>/<方法>` | 决定客户端怎么调到它 | 拼错时注册成功但调用 404 |
| `ContextGetter` | `&Context::charge` | 从上下文取域 stub | 取错域时命令写到别的通道 |
| `StubMethod` | `&ChargeStub::CancelGoal` | 真正执行的动作 | 签名不匹配时编译失败 |
| `IsTerminal` | `IsExploreTerminal` 等谓词 | 判定哪一帧结束流 | 恒为 false 时流不关，客户端挂住 |
| `OkStatusMessage` | `kCancelled` 这类常量 | OK 状态里的文本 | 写错时按文本判断的客户端逻辑失效 |

`MethodPath` 是唯一同时出现在编译期与运行期的字符串：注册时靠它把处理器挂到方法名上，gRPC 靠它
匹配请求。改路径等于改接口，必须同步客户端。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["请求"] --> B["OnRequest(request)"]
  B --> C["Context 取域上下文"]
  C --> D["Stub::Handle*（…, callback）"]
  D --> E["autolink 通道"]
  E --> F["回调帧"]
  F --> G["IsTerminal(frame)"]
  G --> H["Finish(OK)"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C,D,H process
  class F,G data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

一元方法在第三步就返回，流式方法要走完后四步。`StreamHandler` 在 `OnRequest` 里先记一条 ingress
日志再转发，所以日志里的 `goal_id` 一定早于第一帧响应。

## 使用指南

新增一个一元处理器，改两个文件、跑一条命令验证：

1. 在 `autonomy/bridge/grpc/handlers/rpc_<域>_handlers.hpp` 里按现有写法加一条宏，
   `MethodPath` 与 proto 逐字一致。
2. 把新类型名加进 `grpc/server.cpp` 的 `RegisterHandlers<…>` 模板实参列表。
3. 重启后用反射确认它出现在服务里：

```bash
grpcurl -plaintext localhost:5005 list automsgs.rpcs.charge.ChargeService
```

期望输出里包含新方法名；没有则先查注册表，再查路径拼写。注册是显式列表，不存在「写了宏就自动
生效」的路径。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 调用返回 `UNIMPLEMENTED` | 类型没进 `RegisterHandlers` | 补模板实参并重新编译 |
| 服务能起、方法 404 | `MethodPath` 拼错 | 与 proto 的 `package` 和 `service` 比对 |
| 流一直不结束 | `IsTerminal` 谓词不认终止帧 | 换成本域谓词，或补判据 |
| 客户端收到两帧终止 | 手写流重复 `Finish` | 用 `stream_finished_` 这类一次性守卫 |
| 状态字段为空 | 该用 `WRAP` 却用了 `STATUS` | 换成 `WrapHandler` |

## 小结

处理器由签名与转发组成，八个模板覆盖除双向流以外的全部形状。选择靠宏，生效靠注册表；两处都
改才算新增一个方法。数量上 71 个处理器里 48 个来自模板、23 个手写，手写集中在系统服务与三条
需要会话的流上。

## 延伸阅读

- 注册表与漏注册排查：[处理器注册](07_handlers.md)
- 一次调用的五个阶段：[RPC 生命周期](03_rpc_lifecycle.md)
- 71 与 74 的差额来源：[异步 gRPC 框架](01_overview.md)
