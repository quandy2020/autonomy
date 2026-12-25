# 处理器注册

默认行为：处理器类型必须在 `grpc/server.cpp` 的模板实参里出现一次，注册时才用 proto 描述符
校验请求、响应与流类型；任何一项不符，进程在 `Build()` 之前就退出。没有进表的 3 个方法对外
不可见，调用返回 `UNIMPLEMENTED`。

本页范围：注册表的结构、四个校验项、重复与缺失的表现。处理器本身怎么写见
[处理器接口](04_handler_api.md)，服务清单见[服务概述](../rpcs/02_service_overview.md)。

## 注册是一次编译期列表加一次运行期检查

`server.cpp` 里的一张 71 项模板列表交给 `handlers::RegisterHandlers`，后者折叠展开成 71 次
`RegisterHandler<H>()`：

```cpp
template <typename... HandlerTs, typename BuilderT>
void RegisterHandlers(BuilderT& builder) {
    (builder.template RegisterHandler<HandlerTs>(), ...);
}
```

模板包是唯一入口：不写进这张表，处理器类型即使定义了也不会被实例化。注册发生在
`Serve()` 之前的单线程构造阶段，运行期不再增删。

![从模板列表到两级 map 的四步，以及五项检查的失败文本](../images/fig_handler_registry.png)

## 注册表长什么样

| 层 | 类型 | 键 | 值 |
|---|---|---|---|
| 服务 | `std::map<std::string, ServiceInfo>` | 服务全名，如 `automsgs.rpcs.charge.ChargeService` | 该服务的方法表 |
| 方法 | `std::map<std::string, RpcHandlerInfo>` | 方法名，如 `Return` | 工厂与类型信息 |
| 处理器 | `RpcHandlerInfo` | 无 | 请求描述符、响应描述符、工厂 lambda、流类型、完整方法名 |

方法是两级 `map`，所以「查表」是两次字符串比较，与注册了多少个方法无关。`Build()` 遍历
第一级，为每个服务调一次 `AddService`。

## 五项检查

`RegisterHandler` 先解析路径，再由 `CheckHandlerCompatibility` 比对描述符：

| 校验 | 依据 | 不通过的表现 |
|---|---|---|
| 路径以 `/` 开头 | `ParseMethodFullName` 的第一个字符 | `Invalid method name.` |
| 服务存在 | `DescriptorPool::generated_pool()` 按名字查找 | `Unknown service <名字>` |
| 方法存在 | 服务描述符里按方法名查找 | `Unknown method <名字>` |
| 请求与响应类型一致 | 与 proto 的 `input_type` / `output_type` 描述符指针比较 | 描述符不等的 `CHECK` 失败 |
| 流类型一致 | `StreamType` 与 proto 的 `client_streaming`/`server_streaming` 标志 | 四类流里任一项不符即失败 |

五项用的都是 `CHECK` 而不是返回状态码，因此配错的表现是启动即崩溃，日志里带具体服务与方法名。
这条设计把「路径拼错」挡在部署阶段，而不是等客户端调用时才暴露。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["RegisterHandlers：H1…H71"] --> B["RegisterHandler × 71"]
  B --> C["校验"]
  C --> D["rpc_handlers_[服务][方法]"]
  D --> E["Build()"]
  E --> F["AddService(服务, 方法表)"]
  F --> G["收到调用"]
  G --> H["工厂创建 handler"]
  H --> I["OnRequest"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class I entry
  class A,B,C,D,E,G,H process
  class F external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

工厂 lambda 在每次调用时 `make_unique<RpcHandlerType>()`，处理器不跨请求复用，所以成员变量
不能当缓存用。

## 重复与缺失

| 情况 | 机制 | 结果 |
|---|---|---|
| 同一服务同一方法注册两次 | 方法表用 `emplace`，不覆盖已有键 | 先注册的生效，后一条静默失效 |
| 类型写了但没进模板包 | 注册表没有该键 | 调用返回 `UNIMPLEMENTED` |
| 服务名拼错 | 描述符池查不到 | 启动时 `CHECK` 失败 |
| 流类型写错 | 标志位比对失败 | 启动时 `CHECK` 失败 |

「静默失效」最难查：编译通过、启动正常、调用也有响应，只是跑的是另一个处理器。合并分支后如果
出现行为与代码不符，先确认没有同名方法被注册两次。

## 参数

| 设置 | 类型与默认值 | 作用 | 写错的后果 |
|---|---|---|---|
| `enable_server_reflection` | bool，默认关闭 | 暴露 gRPC 反射，`grpcurl list` 依赖它 | 关闭后工具看不到方法，但调用照常 |
| `num_worker_threads` | uint32，0 表示自动 | 处理请求的工作线程数 | 过小时长任务挤压其它请求 |
| `require_robot_id_metadata` | bool，默认关闭 | 要求每个请求带 `robot_id` | 打开后缺元数据的请求全部被拒 |

前两项在 `autonomy/bridge/proto/grpc_options.proto`，第三项与能力声明一起决定「谁能调」。

## 使用指南

确认某方法是否注册，用反射列出服务：

```bash
grpcurl -plaintext localhost:5005 list automsgs.rpcs.mapping.MapService
```

输出里应出现 `automsgs.rpcs.mapping.MapService/DeleteMap` 这类全名。列表为空说明服务名写错；
列表有服务但没有方法，说明方法没进模板包。新增处理器时按同一顺序改两处：先在
`handlers/rpc_<域>_handlers.hpp` 生成类型，再加进 `server.cpp` 的 `RegisterHandlers<…>`，
最后用上面的命令核对。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即退出，日志含 `Unknown service` | 服务全名拼错 | 与 proto 的 `package` + `service` 逐字比对 |
| 启动即退出，日志含描述符不相等 | 请求或响应类型用错 | 换回该方法的 proto 类型 |
| 调用返回 `UNIMPLEMENTED` | 类型没进模板包 | 补模板实参 |
| 行为与代码不符 | 同名方法注册两次 | 删掉重复项，保留先注册的那条 |
| `grpcurl list` 报错 | 反射未开启 | 打开 `enable_server_reflection` |

## 小结

注册是「71 项模板列表 + 一次描述符校验」。校验在启动时完成，检查不过都表现为启动失败；
重复注册则相反——静默保留第一条。排查顺序固定：先看服务在不在，再看方法在不在，最后看类型
对不对。

## 延伸阅读

- 处理器怎么写：[处理器接口](04_handler_api.md)
- 一次调用的阶段：[RPC 生命周期](03_rpc_lifecycle.md)
- 74 与 71 的差额：[异步 gRPC 框架](01_overview.md)
