# 桥接参数配置

桥接的行为由一份配置决定：身份、能力、gRPC 三块。配置在 `bridge/conf/bridge.pb.txt`，
由 `LoadModuleConf("bridge", "bridge.pb.txt")` 或 `--conf=` 载入。本页按「改什么会影响什么」
组织，并给出每一项的默认值与调错的后果。

## 问题与适用场景

同一份桥接程序要同时服务三种部署：本机调试（只允许本机连）、单机出货（对外网卡）、车队上云
（需要鉴权与限流）。三者的差别几乎全在配置里，所以配置的默认值必须选「最安全的一档」——
默认只监听回环、默认不加密、默认要求元数据可开可关。

| 场景 | 结论 | 关键项 |
|---|---|---|
| 本机联调 | 用默认值 | `host` 保持 `127.0.0.1` |
| 对外提供服务 | 改 `host` 并加网关 | `0.0.0.0` + 防火墙 |
| 车队上云 | 开 TLS、开鉴权、开限流 | `tls_*`、`auth_mode`、`rate_limit_qps` |
| 能力协商 | 只关不需要的 | `capabilities` 显式置 false |

![三块配置、能力位三态与重启范围](images/fig_bridge_options.png)

上层三张卡是三块配置与各自唯一的读者：`identity` 只被 `GetInfo` 类接口读，`capabilities` 只被平台侧协商读，`grpc` 被服务端本身读。下面两块是这一页最该记住的两件事——能力位是三态而非布尔，以及哪些改动需要重启。

## 三块配置

| 块 | 内容 | 消费者 |
|---|---|---|
| `identity` | 机器人标识、型号、序列号、版本、车队与站点 | `GetRobotFullInfo` / `GetInfo` |
| `capabilities` | 对外声明支持哪些能力 | 平台侧的能力协商 |
| `grpc` | 地址、端口、线程、平台开关、传输与安全 | 服务端本身 |

三块互不影响：身份用于清点与审计，能力用于协商，gRPC 决定运行参数。改身份不会影响已建立的
连接，但改 `grpc` 下的地址与端口必须重启。

## 对象标识

| 字段 | 默认 | 作用 | 缺失或填错的后果 |
|---|---|---|---|
| `robot_id` | 空 | 唯一标识 | 留空时用主机名；多机同名会导致平台侧串号 |
| `model` | `autonomy` | 机型 | 平台按型号下发参数时会拿错模板 |
| `serial_number` | 空 | 资产追踪 | 空值无法与售后记录对上 |
| `firmware_version` | 空 | 固件版本 | 版本对齐失效，升级判断出错 |
| `software_version` | 空 | 软件版本 | 同上 |
| `fleet_id` | 空 | 车队归属 | 多车队部署时归档到默认组 |
| `site_id` | 空 | 站点 | 同上 |

`robot_id` 的兜底行为值得单独记住：留空不是错误，而是静默用主机名。批量出货时主机名往往
是同一套镜像的默认值，于是几十台机器在平台上显示为同一台。

## 能力协商

`capabilities` 下 14 个 `optional bool` 字段，语义是「未设置即启用」：

$$
\text{advertised}(c)=\begin{cases}
\text{false} & c=\text{显式 false}\\
\text{true} & \text{其余（未设置或 true）}
\end{cases}
$$

这条约定让旧配置保持兼容——新增能力不会因为老配置没写而被误判为不支持。代价是**忘记声明
等于宣称支持**。平台按能力下发任务，声明了却不实现会得到「任务接受但无反馈」的结果。

覆盖的能力包括导航、跟随、遥操、探索、对接、充电、地图管理、建图、定位、传感器录制、
系统监控、远程接管（MRM）、OTA、事件包。

## gRPC 参数

下表默认值取自 `bridge/conf/bridge.pb.txt`：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `host` | string，`127.0.0.1` | 监听地址 | 保持默认只有本机能连；改 `0.0.0.0` 前先确认防火墙 |
| `port` | uint32，5005 | 服务端口 | 与客户端不一致时连接被拒 |
| `num_grpc_threads` | uint32，5 | 完成队列线程 | 过少时并发请求排队 |
| `num_event_threads` | uint32，5 | 事件线程 | 过少时状态推送滞后 |
| `num_worker_threads` | uint32，0 | Action 阻塞线程，0 表示按事件线程推算 | 显式设 1 会让并发 Action 串行 |
| `enable_health_check` | bool，true | 健康检查 | 关闭后编排系统无法探活 |
| `enable_server_reflection` | bool，false | 反射（`grpcurl list`） | 关闭时无法列出服务，调试不便 |
| `enable_metadata_interceptor` | bool，true | 元数据拦截器 | 关闭后无法按来源做校验 |
| `require_robot_id_metadata` | bool，false | 是否强制携带 `robot_id` | 打开后缺元数据的请求全部拒绝 |
| `enable_rate_limit` | bool，false | 限流 | 关闭时恶意客户端可打满线程 |
| `rate_limit_qps` | double，注释值 50 | 每秒请求上限 | 过低会拒绝正常业务 |
| `max_receive_message_bytes` | int32，0 → 100 MiB | 单条消息上限 | 过小导致大请求被拒 |
| `max_send_message_bytes` | int32，0 → 100 MiB | 单条响应上限 | 同上 |
| `keepalive_time_ms` | int32，0 → 关闭 | 保活间隔 | 开启后过小会被中间设备判为异常 |
| `enable_ssl_encryption` | bool，false | TLS 开关 | 打开但证书路径错时服务起不来 |
| `auth_mode` | AuthMode 枚举，`AUTH_MODE_NONE` | 鉴权模式：NONE / TLS / BEARER_TOKEN | 对外部署留 NONE 等于无鉴权 |

`num_worker_threads` 的推算公式写在 proto 注释里：

$$
n_{\text{worker}}=\begin{cases}
\max\bigl(2,\ \lfloor n_{\text{event}}/2\rfloor\bigr) & n_{\text{worker}}=0\\
 n_{\text{worker}} & \text{否则}
\end{cases}
$$

$n_{\text{event}}=5$ 时得到 2。这组线程只服务阻塞型 Action 的接受与取消，与 gRPC 的完成队列
线程是两回事。

## 数据流与接口

| RPC 组 | 读取的配置块 | 说明 |
|---|---|---|
| `GetInfo` / `GetRobotFullInfo` | `identity` | 清点与审计 |
| 能力协商类 | `capabilities` | 平台据此决定下发哪些任务 |
| 全部 RPC | `grpc` | 端口、线程、限流、鉴权 |

配置在进程启动时读入并构造服务端，运行期不改。要改端口或线程必须重启进程——这一点与
代价地图的插件列表相同。

## 使用指南

最小改动场景：只改身份，其余保持默认。

```text
identity {
  robot_id: "r-0001"
  model: "autonomy-l1w"
  serial_number: "SN20261209001"
  software_version: "0.4.0"
  fleet_id: "fleet-a"
  site_id: "bj-1"
}
```

对外提供服务时改两处，并按需加安全项：

```text
grpc {
  host: "0.0.0.0"
  port: 5005
  enable_rate_limit: true
  rate_limit_qps: 50
  rate_limit_burst: 50
  enable_ssl_encryption: true
  tls_cert_path: "/etc/autonomy/tls/server.crt"
  tls_key_path:  "/etc/autonomy/tls/server.key"
  auth_mode: AUTH_MODE_BEARER_TOKEN
}
```

打开反射后可以直接用命令行确认服务是否就绪：

```bash
grpcurl -plaintext localhost:5005 list
grpcurl -plaintext localhost:5005 describe automsgs.rpcs.system.SystemService
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 外部机器连不上 | `host` 仍是 `127.0.0.1` | 改成监听地址并放行端口 |
| `grpcurl list` 返回空 | 反射关闭 | 打开 `enable_server_reflection` |
| 平台显示多台同名机器 | `robot_id` 留空，回落到主机名 | 显式填写 |
| 平台下发了不支持的任务 | 能力未显式关闭 | 在 `capabilities` 里置 false |
| 全部请求被拒 | 打开了 `require_robot_id_metadata` 但客户端没带 | 补元数据或关掉该开关 |
| 大请求被拒 | 消息上限过小 | 提高 `max_receive_message_bytes` |
| 服务起不来 | TLS 打开但证书路径错 | 核对三个路径与实际文件 |

## 小结

三块配置各自独立：身份决定平台上叫什么，能力决定平台敢下发什么，gRPC 决定能不能连上、能连
多少。默认值都选在安全一侧——只监听回环、不开加密、不开限流，因此对外部署必须显式改动，
而不是「照默认跑」。

## 延伸阅读

- 桥接整体结构：[桥接架构](02_architecture.md)
- gRPC 服务端实现：[gRPC 服务端](04_grpc.md)
- 对外接口清单：[RPC 协议](03_rpc_protocol.md)
