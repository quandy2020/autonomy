# 桥接集成

默认行为：新增一个对外能力要动五处——IDL、stub、装配、处理器、注册表。漏掉哪一处，症状不同：
编译失败、启动崩溃、调用返回 `UNIMPLEMENTED`，或者最麻烦的「调用成功但机器人没动」。

本页范围：五个落点的位置与验收顺序、四类对象的生命周期归属、能力声明的实际作用。处理器语法见
[处理器接口](04_handler_api.md)，注册校验见[处理器注册](07_handlers.md)。

![五个落点与各自漏掉的症状，按从左到右的顺序补](../images/fig_bridge_points.png)

## 五个落点

| 落点 | 文件 | 做什么 | 漏掉的症状 |
|---|---|---|---|
| IDL | `automsgs/proto/rpcs/<域>.proto` | 声明 rpc 与消息 | 生成代码里没有类型 |
| stub | `grpc/clients/<域>_stub.{hpp,cpp}` | 持有 node，读状态、写命令 | 处理器编译不过 |
| 装配 | `grpc/domains.hpp`、`grpc/context.{hpp,cpp}` | 建 stub、暴露 getter | `&Context::<域>` 取不到 |
| 处理器 | `grpc/handlers/rpc_<域>_handlers.hpp` | 生成处理器类型 | 类型不存在 |
| 注册 | `grpc/server.cpp` 的 `RegisterHandlers<…>` | 加入模板实参 | 调用返回 `UNIMPLEMENTED` |

装配顺序有依赖：`DomainBundle` 先建 `MappingStub`、后建 `MapServiceStub`，因为后者要拿前者的指针。
新增跨域依赖时同样按「被依赖者在前」排列，否则构造期就是空指针。

## 四类对象，四种生命周期

| 对象 | 归属 | 存活期 | 说明 |
|---|---|---|---|
| `Context` | `server.cpp` 构造一次 | 进程 | 持有 muxer、幂等缓存、StateHub、线程池、域包 |
| `DomainBundle` | `Context` 成员 | 进程 | 唯一持有 11 个 stub，析构时先拆 stub 再拆取消钩子 |
| stub | `DomainBundle` 的 `UniquePtr` | 进程 | 构造时接 node，通道句柄常驻 |
| 处理器 | 工厂 lambda | 单次 RPC | 无状态，只借用 `Context` |

处理器**不是**进程级对象：每次调用 `make_unique` 一个，调用结束即销毁。把缓存写进处理器成员，
下一次调用就归零；要跨请求保留的状态必须放进 `Context`、`StateHub` 或域 stub。

## 通道绑定

| 方向 | 谁做 | 失败表现 |
|---|---|---|
| 读当前值 | stub 构造时接 reader 或缓存 | 读到默认值，看起来「状态一直是 0」 |
| 写命令 | 处理器经 stub 写通道 | 调用成功但机器人不动 |
| 合并快照 | `StateHub` 把 `/robot_state` 与槽位叠加 | 平台看到过期的活动任务 |

处理器不直接持有通道，所有读写都过 stub。这条边界让「换通道名」只需改一处，也让处理器可以在
单测里用假 stub 替身。

## 能力声明

`capabilities_options` 里每个域是 `optional bool`，未设置等于启用。`SystemService/GetCapabilities`
只把它回填成响应，不改变注册表——写 `false` 的平台不展示该域，但方法仍然可调。

「声明」与「实现」是两件事：声明靠配置，实现靠注册表。要真正关掉一个能力，得同时改配置与
注册表，或者在下发前用能力位过滤。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["proto 生成的消息"] --> B["处理器 OnRequest"]
  B --> C["Context 取域上下文"]
  C --> D["域 Stub"]
  D --> E["autolink 通道"]
  E --> F["业务域"]
  F --> G["响应 / 反馈帧"]
  G --> H["处理器回写"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B entry
  class C,D,F,H process
  class A,G data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

链路里每一段都能单独验证：proto 用编译，stub 用单元测试，通道用 `autolink channel echo`，处理器用
`grpcurl`。排障时从后往前走，先确认最外层能不能调到。

## 使用指南

接入一个新域的推荐顺序与验收动作：

1. 改 proto 并重新生成 `automsgs`，确认新消息类型能编译。
2. 写 stub，构造参数接收 `autolink::Node`，读写都在这里。
3. 在 `DomainBundle` 里加成员与 getter，在 `Context` 里暴露 `&Context::<域>`。
4. 在 `rpc_<域>_handlers.hpp` 用宏生成处理器。
5. 把类型加进 `server.cpp` 的注册表。
6. 启动后验证：

```bash
grpcurl -plaintext localhost:5005 list automsgs.rpcs.<域>.<服务>
```

能列出方法说明前五步都成立；调用返回业务错误说明链路已通、问题在域侧；返回 `UNIMPLEMENTED`
说明第 5 步漏了。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 编译找不到处理器类型 | 宏写在 `.cpp` 或拼错域名 | 放回头文件，核对命名 |
| 启动时 `Unknown service` | proto 包名与服务名不一致 | 与 IDL 逐字比对 |
| 调用成功但无动作 | 通道名或消息类型不匹配 | 核对 stub 的读写通道 |
| 状态永远是默认值 | stub 没订阅成功 | 查 node 与通道名 |
| 平台看不到服务 | 能力位被显式关掉 | 改 `capabilities_options` |
| 重启后行为变化 | 状态被写进处理器成员 | 移到 `Context` 或 stub |

## 小结

集成是五个落点加四类生命周期。处理器每次调用新建，状态必须外置；通道只在 stub 里出现；
能力声明只影响平台展示，不影响可调用性。验收顺序从 `grpcurl list` 开始，往回推到通道。

## 延伸阅读

- 处理器怎么写：[处理器接口](04_handler_api.md)
- 注册与校验：[处理器注册](07_handlers.md)
- 准入与队列：[双队列与准入](02_dual_queue.md)
