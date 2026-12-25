# 平台策略与测试

桥接在处理器之前还有一层**平台层**：日志、鉴权、元数据校验、限流、追踪，五个拦截器按固定顺序串成
一条链。这一层没有 RPC 入口，只能通过配置与测试观察，因此单独成页。仓库里 `bridge/test/` 有 22 个
测试文件专门覆盖它。

## 问题与适用场景

同一份桥接要服务本机调试、单机出货、车队上云三种部署。三者的差别不在业务逻辑，而在「允不允许
匿名请求、要不要限速、要不要记审计」。把这类横切逻辑写进每个处理器会重复二十遍，写成一个拦截器
链则只在一个地方配置。

| 场景 | 需要开什么 | 说明 |
|---|---|---|
| 本机调试 | 只开日志 | 其余全关，行为最接近「裸 RPC」 |
| 单机出货 | 日志 + 元数据 | 强制 `x-robot-id` 便于追溯 |
| 车队上云 | 日志 + 鉴权 + 元数据 + 限流 | 缺一不可 |
| 性能压测 | 关追踪与日志细节 | 拦截器本身有开销 |

## 拦截器链

链的构造在 `autonomy/bridge/tools/interceptors/server_interceptor_chain.hpp`，顺序是硬编码的：

![拦截器与测试用例的覆盖映射：每个用例证明哪一道拦截](../images/fig_test_map.png)

| 序号 | 拦截器 | 生效条件 | 拒绝时的语义 |
|---|---|---|---|
| 1 | `LoggingInterceptor` | **总是开启** | 不拒绝，只记录 |
| 2 | `AuthInterceptor` | `auth_mode == AUTH_MODE_BEARER_TOKEN` | 未授权 |
| 3 | `MetadataInterceptor` | `enable_metadata_interceptor` | 缺 `x-robot-id` |
| 4 | `RateLimitInterceptor` | `enable_rate_limit` 且 `rate_limit_qps > 0` | 超频 |
| 5 | `OtelInterceptor` | `enable_opentelemetry` | 不拒绝，只追踪 |

顺序不能换的原因：鉴权必须在元数据校验之前——未授权的请求不该暴露「你少了哪个键」这类信息；限流
放在最后，避免把合法但高频的请求误判为鉴权失败。日志排第一是因为它要记录所有被后续拦截器拒掉的
请求。

$$
\text{admit}(r)=\text{auth}(r)\wedge\text{meta}(r)\wedge\text{rate}(r)
$$

三个判定是与关系，任一为假即拒绝；日志与追踪不影响结果。

## 四个策略

每个策略都是独立的小类，可以单独测：

| 策略 | 文件 | 关键实现 |
|---|---|---|
| 令牌桶限流 | `policy/rate_limit/token_bucket.*` | 按时间补币，容量为 burst |
| 截止时间 | `policy/reliability/deadline_policy.*` | 判断 deadline 是否已过期 |
| 令牌鉴权 | `policy/auth/token_authenticator.*` | 比对 `authorization` 头 |
| 元数据校验 | `policy/metadata/metadata_validator.*` | 校验必填键是否非空 |

令牌桶是这套策略里唯一有状态的，它的补币公式很直接：

$$
\text{tokens}\leftarrow\min\bigl(\text{burst},\ \text{tokens}+\Delta t\cdot\text{qps}\bigr)
$$

$$
\text{allow}\iff \text{tokens}\ge1,\quad\text{允许时}\ \text{tokens}\leftarrow\text{tokens}-1
$$

`qps ≤ 0` 时直接放行（`enabled()` 返回 false），也就是「关掉限流」等价于「不限速」而不是「每秒 0 个」。
burst 决定突发容量：`qps=50`、`burst=50` 意味着最多允许 50 个瞬时请求，之后按 50/s 补充。

## 测试覆盖

`bridge/test/` 下 22 个测试文件（另有一份 `README.md`）分两层：

| 层 | 数量 | 目录 | 特点 |
|---|---|---|---|
| 单元测试 | 17 | `unit/` | 不需要起服务，直接测策略与组件 |
| 功能测试 | 5 | `functional/` | 起服务，验证端到端行为 |

单元测试按被测对象分三组：

| 组 | 文件 | 覆盖什么 |
|---|---|---|
| `unit/grpc/` | 7 个 | `task_muxer`、`idempotency`、`rpc_status`、`command_dispatch`、`session_gate`、`work_scheduler`、`cancel_registry` |
| `unit/policy/` | 4 个 | `token_bucket`、`deadline_policy`、`token_authenticator`、`metadata_validator` |
| `unit/tools/` | 6 个 | 五个拦截器 + `channel_args_builder` + `credentials_factory` |

功能测试五个，全部围绕「平台层是否真的拦住了」：

| 文件 | 验证什么 |
|---|---|
| `functional/auth_enforcement_test.cpp` | 开鉴权后匿名请求被拒 |
| `functional/metadata_enforcement_test.cpp` | 强制 `x-robot-id` 后缺失请求被拒 |
| `functional/rate_limit_enforcement_test.cpp` | 超过 qps 后被拒 |
| `functional/health_service_test.cpp` | 健康检查在平台层之下仍可达 |
| `functional/platform_bootstrap_test.cpp` | `ApplyPlatform` 能按配置装配出正确的链 |

这份划分本身是一份设计说明：七个 `unit/grpc/` 对应准入链上的七个组件（幂等、独占槽、取消登记、
调度、命令分发、会话门、状态映射），四个 `unit/policy/` 对应四个策略，六个 `unit/tools/` 对应
五个拦截器加两个装配助手。被测对象与文件一一对应，没有「大而全」的集成测试文件。

## 数据流与接口

RPC 进入处理器前依次经过四个可选拦截器，顺序固定，关闭的拦截器直接跳过：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["RPC 到达"] --> B["Logging"]
  B --> C["认证：AUTH_MODE_BEARER_TOKEN<br/>开关开启时比对 authorization"]
  C --> D["Metadata：开关开启时校验 x-robot-id"]
  D --> E["RateLimit：开关开启时走令牌桶"]
  E --> F["处理器"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,D,E,F process
  class B data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

被拒的请求在拦截器里就返回，不会进入处理器——所以「平台层拒绝」与「业务失败」在客户端看起来都是
一个错误码，区别只在码值与是否消耗了准入资源。平台层拒绝**不占用**独占槽，也不写幂等缓存。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `enable_metadata_interceptor` | bool，true | 是否装元数据拦截器 | 关闭后 `x-robot-id` 不再校验 |
| `require_robot_id_metadata` | bool，false | 是否强制非空 | 打开后缺键请求全拒 |
| `auth_mode` | AuthMode 枚举，`AUTH_MODE_NONE` | 鉴权模式 | 留 NONE 等于无鉴权 |
| `enable_rate_limit` | bool，false | 是否限流 | 关闭时令牌桶不构造 |
| `rate_limit_qps` | double，注释值 50 | 每秒补币数 | ≤0 等价于关闭 |
| `rate_limit_burst` | uint32，注释值 50 | 桶容量 | 过小会把突发打回 |
| `enable_opentelemetry` | bool，false | 是否装追踪 | 打开会增加每请求开销 |
| `enable_ssl_encryption` | bool，false | TLS | 与客户端 `--tls` 必须一致 |

`auth_mode` 有三个取值：`AUTH_MODE_NONE`(0)、`AUTH_MODE_TLS`(1)、`AUTH_MODE_BEARER_TOKEN`(2)。注意
`AUTH_MODE_TLS` **不会**装 Auth 拦截器——链里只在 `BEARER_TOKEN` 时才加鉴权。想同时要 TLS 与令牌，
必须选 `BEARER_TOKEN` 并另外打开 `enable_ssl_encryption`。

## 使用指南

上线前用自检确认链装对了：

```bash
autonomy.bridge -t          # ApplyPlatform 会构造一次链并报告结果
autonomy.bridge --print-config   # 确认 qps/burst/auth_mode 的实际值
```

逐个验证四层是否真的生效，各用一条命令：

```bash
autonomy.bridge call SystemService/Heartbeat -d '{"sequence":1}'                     # 基线
--bearer wrong-token                                                               # 鉴权
-H 'x-request-id: abc'                                                             # 缺 x-robot-id
（循环 100 次）                                                                    # 限流
```

限流不要用单条命令验证：令牌桶的 burst 会吸收掉前几十个请求，只有连续请求才能看出拒绝。

跑测试：

```bash
# 只跑平台策略相关
bazel test //autonomy/bridge/test/unit/policy/...
bazel test //autonomy/bridge/test/unit/tools/...
# 功能测试
bazel test //autonomy/bridge/test/functional/...
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 所有请求被拒但码值一致 | 鉴权模式配错 | 核对 `auth_mode` 与客户端 `--bearer` |
| 开了 TLS 但没令牌校验 | 选了 `AUTH_MODE_TLS` | 改 `BEARER_TOKEN` + `enable_ssl_encryption` |
| 限流把正常遥控打回 | 按调用数算而遥控按帧发 | 按最高帧率设 `rate_limit_qps` |
| 限流完全没生效 | `rate_limit_qps` 为 0 | 设为正值 |
| 缺键请求未被拒 | `require_robot_id_metadata` 为 false | 显式打开 |
| `-t` 报平台初始化失败 | 证书或令牌文件路径错 | 按报错改路径 |
| 压测时延迟偏高 | 追踪与日志全开 | 压测时关 OTel |

第四条是最容易漏的：`enable_rate_limit: true` 但 `rate_limit_qps` 保持 0 时，链里**不会**构造令牌桶
（条件是 `enable_rate_limit() && rate_limit_qps() > 0.0`），表现为「开了限流却完全不限」。

## 小结

平台层是五个拦截器的固定顺序：日志 → 鉴权 → 元数据 → 限流 → 追踪，前三者构成准入的与关系。
四个策略各自可测，令牌桶是唯一有状态的。22 个测试文件按「被测对象」拆分，七个 `unit/grpc/` 正好
对应准入链的七个组件。两处配置陷阱：`AUTH_MODE_TLS` 不装鉴权拦截器；`qps=0` 会让限流静默失效。

## 延伸阅读

- 准入五道闸的运行时视角：[双队列与准入](../grpc/02_dual_queue.md)
- 配置项全集与默认值：[桥接参数](../01_options.md)
- 命令行如何验证每一层：[接入与验证](01_connection_guide.md)
- 状态码分层：[公共类型](03_common_types.md)
