# 接入与验证

桥接进程自带一个命令行客户端：同一次启动，不带子命令是**起服务**，带 `call` / `list` / `describe`
是**当客户端**。这省掉了「为了测一个 RPC 去装 grpcurl」这一步，也让现场排障只需一个二进制。

## 问题与适用场景

接入方通常按三步走：确认服务在、确认方法签名对、发一次真实请求。三步都在同一台机器上做时，用
自带的 CLI 最快；跨机器或有流式方法时，才需要通用工具。这一页按这四件事组织：启动、自检、调用、
以及流式方法的替代方案。

| 要做的事 | 用什么 | 说明 |
|---|---|---|
| 确认配置读对了 | `autonomy.bridge -n` | 打印摘要后退出，不起服务 |
| 确认平台层能初始化 | `autonomy.bridge -t` | 加载配置 + 平台自检后退出 |
| 看有哪些服务与方法 | `list` / `describe` | 不需要反射开关 |
| 发一次一元调用 | `call <METHOD>` | 支持 JSON、metadata、TLS、超时 |
| 调双向流 | `grpcurl` 或 `automsgs/tools/cli/rpc-cli.py` | 自带 CLI 不支持客户端流 |

## 启动与两种自检

![四级台阶各证明一件事](images/fig_bridge_ladder.png)

左边四级是推荐的验证顺序，右边是跳级的代价：跳过 `-n` 会在建服务时报配置错，跳过 `-t` 要等
第一次真实调用才发现证书或令牌路径有问题。底栏那条提醒同样重要——`call` 只覆盖一元请求。

```bash
autonomy.bridge                        # 起服务，默认读 bridge.pb.txt
autonomy.bridge -c /etc/autonomy/bridge.pb.txt
autonomy.bridge -n                     # dry-run：加载配置、打印摘要、退出
autonomy.bridge -t                     # self-test：加载配置 + ApplyPlatform 检查，退出
autonomy.bridge --print-config         # 打印加载后的完整 BridgeOptions 文本
```

`-n` 与 `-t` 的区别值得分清：前者只证明「配置能解析」，后者还证明「平台层能初始化」——证书路径、
令牌文件、限流参数这些只有到 `ApplyPlatform` 才会被真正校验。上线前跑 `-t`，本地调参跑 `-n`。

`--host` / `--port` 是唯一两个可以覆盖配置文件的服务端选项。其余全部来自 proto 配置，这也解释了
为什么改线程数必须重启：它们在进程启动时构造线程池。

## 三种客户端动作

```bash
autonomy.bridge list                       # 所有服务
autonomy.bridge list SystemService         # 某个服务的方法
autonomy.bridge describe SystemService/Heartbeat
autonomy.bridge describe automsgs.rpcs.system.SystemHealth
```

方法名支持三种写法，解析器按顺序识别：

| 写法 | 例子 | 适用 |
|---|---|---|
| 短名 | `SystemService/Heartbeat` | 手敲 |
| 全限定名 | `automsgs.rpcs.system.SystemService/Heartbeat` | 脚本 |
| 唯一类名 | `Heartbeat` | 只有一处定义时 |

第三种写法在重名时会失败——`GetStatus` 在十个服务里都有，必须带服务名。

调用一元方法：

```bash
autonomy.bridge call SystemService/Heartbeat -d '{"sequence": 1}'
autonomy.bridge call SystemService/GetInfo -d '{}'
autonomy.bridge call NavigationService/Navigate -d @nav.json --target 127.0.0.1:5005
```

`-d` 支持内联 JSON 与 `@文件` 两种形式，缺省是 `{}`。

## 元数据与鉴权

三个 metadata 键是硬编码的常量，写在 `policy/metadata/metadata_keys.hpp`：

| 常量 | 实际键名 | 用途 |
|---|---|---|
| `kMetadataKeyRobotId` | `x-robot-id` | 机器人标识；`require_robot_id_metadata` 打开时必填 |
| `kMetadataKeyAuthorization` | `authorization` | 令牌，格式 `Bearer <token>` |
| `kMetadataKeyRequestId` | `x-request-id` | 请求追踪 |

客户端两个语法糖直接对应前两个键：

```bash
autonomy.bridge call SystemService/Heartbeat \
  --bearer secret --robot-id robot-1
```

需要别的键时用可重复的 `-H`：

```bash
autonomy.bridge call SystemService/GetStatus -H 'x-request-id:abc-123'
```

最容易踩的坑：键名是 `x-robot-id`，**不是** `robot_id`。用 `-H 'robot_id: r001'` 时服务端查不到这个
键，若 `require_robot_id_metadata` 打开，请求会被判为「缺 x-robot-id」。

另外三个影响连接本身的开关：

| 选项 | 作用 | 与服务端配置的配合 |
|---|---|---|
| `--target <HOST:PORT>` | 目标地址，默认 `127.0.0.1:5005` | 需与服务端 `grpc.port` 一致 |
| `--timeout <SEC>` | deadline，默认 30 | 服务端 `DeadlinePolicy` 会校验是否已超时 |
| `--tls` | 走 TLS 而非 plaintext | 服务端 `enable_ssl_encryption` 必须为 true |

`--tls` 与服务端开关必须同时成立：只开一端会握手失败，而不是回退到明文。

## 流式方法的替代

自带 CLI 只覆盖一元调用。proto 注释里写明了原因：客户端流与双向流需要持续写 stdin，命令行交互
不适合。三类流分别这样测：

| 流类型 | 例子 | 用什么 |
|---|---|---|
| 服务端流 | `Navigate`、`Return`、`Follow` | `grpcurl`（能持续读） |
| 客户端流 | — | `automsgs/tools/cli/rpc-cli.py` |
| 双向流 | `TeleopService/Velocity` | 同上，或自写 gRPC 客户端 |

服务端流用 `grpcurl` 时同样要带 metadata：

```bash
grpcurl -plaintext -H 'x-robot-id: robot-1' \
  -d '{"waypoints": [{"pose": {"position": {"x": 3.0, "y": 1.0}}}]}' \
  localhost:5005 automsgs.rpcs.navigation.NavigationService/Navigate
```

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[autonomy.bridge] -->|无子命令| B[BridgeServer]
  B --> C[gRPC :5005]
  A -->|list / describe| D[反射 / 描述符]
  A -->|call| E[客户端桩]
  E --> F[metadata: x-robot-id / authorization]
  F --> C

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,D,F process
  class C,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

客户端动作不经过服务端的处理器层，它直接对 `:5005` 发起真实调用——所以 `call` 成功就说明整条链路
（网络、鉴权、准入、域 stub）都通，这是它比「看日志」更有价值的地方。

## 参数

| 选项 | 默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `-c, --conf` | `bridge.pb.txt` | 配置文件 | 路径错时五级查找可能命中别的文件 |
| `-n, --dry-run` | 开关，缺省关 | 加载配置后退出 | 不校验平台层 |
| `-t, --self-test` | 开关，缺省关 | 加载 + 平台自检后退出 | 证书/令牌错时在这里暴露 |
| `--host` / `--port` | 取自配置 | 覆盖监听地址 | 只影响服务端 |
| `--print-config` | 开关，缺省关 | 打印生效配置 | 用于确认覆盖是否生效 |
| `--target` | `127.0.0.1:5005` | 客户端目标 | 与服务端端口不一致时连接被拒 |
| `-H, --header` | 空 | 附加 metadata，可重复 | 键名写错时服务端视为缺失 |
| `--bearer` | 空 | `authorization: Bearer <token>` | 服务端 `AUTH_MODE_BEARER_TOKEN` 时必须给 |
| `--robot-id` | 空 | `x-robot-id` | 强制元数据模式下必填 |
| `--timeout` | 30 | deadline 秒 | 过小时慢调用被判超时 |
| `--tls` | false | 使用 TLS | 与服务端开关不匹配时握手失败 |

## 使用指南

上线检查顺序，四条命令覆盖：

```bash
autonomy.bridge -n                     # 1. 配置能解析
autonomy.bridge -t                     # 2. 平台层能初始化
autonomy.bridge list SystemService     # 3. 服务已注册
autonomy.bridge call SystemService/Heartbeat -d '{"sequence":1}'   # 4. 链路通
```

第 4 步失败但第 3 步成功，说明服务已注册而下游域没起来——`Heartbeat` 不依赖任何域，它失败通常
意味着 auth 或 metadata 校验没过。

确认某个请求为什么被拒，把 `-v` 打开看实际方法路径：

```bash
autonomy.bridge call NavigationService/Navigate -d @goal.json -v
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 连接被拒 | 端口/地址不一致 | 核对 `--target` 与服务端 `grpc.port` |
| `require_robot_id_metadata` 下全拒 | 用了 `robot_id` 而非 `x-robot-id` | 改用 `--robot-id` 或 `-H 'x-robot-id:…'` |
| TLS 握手失败 | 只有一端开了 TLS；服务端启了但证书不可读也会回落明文 | 两端一致；服务端日志搜 `falling back to insecure` |
| `list` 看不到服务 | 服务未注册或进程未起 | 先跑 `-t` 自检 |
| `describe` 找不到类型 | 类型未被编译进描述符集 | 用服务名而非消息名 |
| 慢调用被判超时 | `--timeout` 小于实际耗时 | 提高或改用流 |
| 双向流调不通 | 自带 CLI 不支持客户端流 | 用 `rpc-cli.py` 或 grpcurl |
| `-t` 通过但服务起不来 | 端口被占用 | 查端口 |

第三行容易误判：服务端 `enable_ssl_encryption: true` 不代表它真在跑 TLS。证书或私钥读不到时 `CredentialsFactory` 会打一条 AERROR 后回落明文，客户端带 `--tls` 就握手失败。

## 小结

一个二进制两副面孔：不带子命令起服务，带 `call`/`list`/`describe` 当客户端。三个 metadata 键是
`x-robot-id`、`authorization`、`x-request-id`，前两个有 `--robot-id` / `--bearer` 语法糖。`-n` 只验
配置，`-t` 还验平台层；流式方法要用 `grpcurl` 或 `rpc-cli.py`。

## 延伸阅读

- 桥接参数与默认值：[桥接参数](../01_options.md)
- gRPC 服务端结构与线程：[gRPC 服务端](../04_grpc.md)
- 状态码与成功判定：[公共类型](03_common_types.md)
- 平台策略与测试覆盖：[平台策略与测试](12_integration_tests.md)
