# RPC 协议

对外接口用 gRPC，消息用 protobuf，服务定义集中在一个独立目录。本页说明协议的组织方式
与调用语义。

## 服务清单

| 服务文件 | 领域 |
|---|---|
| `navigation` | 目标下发与状态 |
| `follow` | 跟随目标与控制 |
| `teleop` | 速度与模式 |
| `charge` | 回充 |
| `mapping` | 建图 |
| `localization` | 位姿与重定位 |
| `sensor` | 传感器状态 |
| `system` | 系统控制 |
| `exploration` | 探索任务 |
| `voice` | 语音交互 |
| `common` | 公共类型 |

十一个文件中，`common` 不定义服务，只放共享类型。

## 三种调用形态

| 形态 | 数量 | 代表方法 | 特点 |
|---|---|---|---|
| 一元 unary | 63 | `SystemService/GetStatus` | 一问一答，返回即结束 |
| 服务端流 | 10 | `NavigationService/Navigate` | 一次请求多次响应，`ARRIVED` 之后流仍开 |
| 双向流 | 1 | `TeleopService/Velocity` | 遥控指令本身就是流，断流即停 |
| 客户端流 | 0 | —— | 仓库里没有定义 |

![三种调用形态与代表方法](images/fig_rpc_call_shapes.png)

十个服务里只有一条双向流，其余流式方法都是「一次请求、持续推送」。没有客户端流：批量上传
由调用方拆成多次一元调用，流中断后用 `GetStatus` 看「还在不在跑」，不重放历史——它只分两态，
详情见[查询接口](rpcs/04_query_api.md)。这张图看三行的箭头
方向——上行箭头是客户端发出，下行是服务端推送。

## 统一响应

改动类一元 RPC（`Pause`、`EmergencyStop` 等）直接返回 `automsgs.rpcs.common.Status`。
查询类返回各自的响应类型；流式方法把 `Status` 放在响应的第一个字段：

| 项 | 位置 | 作用 |
|---|---|---|
| `code` | `Status.code` | `StatusCode` 枚举，`OK = 0` |
| `message` | `Status.message` | 人类可读的原因 |
| `x-request-id` | gRPC metadata | 对账用的请求标识，响应体里没有 |

并发请求靠 metadata 的 `x-request-id` 对账，日志拦截器会原样打印它。响应体只带业务状态，
不要指望在 `Status` 里找到请求 id。

## 调用约定

| 约定 | 说明 |
|---|---|
| 幂等优先 | 重复调用不应产生副作用叠加 |
| 超时必设 | 客户端必须设置超时 |
| 状态必读 | 不只看是否返回，要看状态码 |

第二条最容易被忽略：不设超时的客户端会在网络抖动时长时间挂起。

## 与内部通道的关系

| 层 | 语义 |
|---|---|
| RPC | 面向任务的命令 |
| 通道 | 面向数据的流 |

两者不一一对应：一个导航命令可能触发多个通道上的数据流。

## 版本演进

| 变更 | 兼容性 |
|---|---|
| 加字段 | 兼容 |
| 加方法 | 兼容 |
| 改语义 | 不兼容 |
| 删方法 | 不兼容 |

第三条在对外接口上代价最高：外部客户端的升级不由本仓库控制。

## 最小调用示例

打开反射后先确认服务与方法：

```bash
grpcurl -plaintext localhost:5005 list
grpcurl -plaintext localhost:5005 describe automsgs.rpcs.navigation.NavigationService
```

返回 `Status` 的一元调用：

```bash
grpcurl -plaintext -H 'x-request-id: demo-1' -d '{"goal_id": ""}' \\
  localhost:5005 automsgs.rpcs.navigation.NavigationService/Pause
```

流式导航带 `waypoints`，服务端持续推送 `NavigateResponse`：

```bash
grpcurl -plaintext -H 'x-request-id: demo-2' -d '{
  "waypoints": [{"header": {"frame_id": "map"},
                 "pose": {"position": {"x": 2.0, "y": 1.0}}}]
}' localhost:5005 automsgs.rpcs.navigation.NavigationService/Navigate
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 调用返回未知状态 | 服务端未部署该方法 | 核对版本 |
| 长时间无响应 | 未设超时 | 客户端补超时 |
| 响应与请求错配 | 没记 `x-request-id` | 客户端带同一 id，按日志对账 |
| 字段缺失 | 版本不一致 | 对齐定义 |

## 小结

RPC 协议按领域拆成十一个文件，以一元调用为主、服务端流推送状态。三条约定（幂等、超时、
读状态码）决定调用是否可靠。

## 延伸阅读

- 服务清单： [RPC 服务](rpcs/02_service_overview.md)
- gRPC 实现： [gRPC](04_grpc.md)
- 消息定义： [消息定义章节](../14_Commsgs/00_guide.md)
