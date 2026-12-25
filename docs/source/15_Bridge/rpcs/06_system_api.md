# 系统控制

`SystemService` 是接口面里最大的一个：**17 个 RPC，全部一元**。它管三件事——整体状态（心跳、
信息、健康）、安全（急停、清空目标）、管理面（重启模块、OTA、配置包、事件包）。

## 问题与适用场景

安全动作必须能抢在命令流之前生效，且不能被命令流阻塞。急停因此是一元调用：不排队、不跟进流、
立即改一个锁存位，让后续所有 `TryAcquire` 失败。管理面动作（重启模块、升级）则相反——它们耗时
长、不能打断正在跑的任务，所以都需要先确认没有活动目标。

| 需求 | 方法 | 说明 |
|---|---|---|
| 停机 | `EmergencyStop` | 置锁存，之后所有命令被拒 |
| 恢复 | `ClearEmergencyStop` | 解除锁存，**不恢复**旧目标 |
| 清场 | `CancelAllGoals` | 清空活动目标与槽位 |
| 判断能否下命令 | `GetActiveGoal` | 非空即被占 |
| 运维排查 | `GetHealth` | 通道、延迟、进程三组明细 |
| 重启单模块 | `RestartModule` | 按 launch 名重启 |
| 升级 | `StartOta` / `GetOtaStatus` / `AbortOta` | 三段式 |
| 下发配置 | `ApplyConfigPackage` | 支持 `dry_run` |

## 健康模型

![监视器与健康字段](../images/fig_health_model.png)

`SystemHealth` 的注释写明「Matches autonomy::system::monitor」，字段与监视器一一对应：

| 字段 | 类型 | 来源 |
|---|---|---|
| `hazard_level` | enum | 聚合结论：`OK`(1) / `WARN`(2) / `ERROR`(3) |
| `mrm_active` | bool | MRM 正在发零速 |
| `emergency_stop_latched` | bool | 急停锁存（RPC 或外部硬件） |
| `host` | `HostResourceSnapshot` | CPU / 内存 / 磁盘 / 负载 / NTP 偏移 |
| `channels[]` | `ChannelHealth` | 每通道 `ever_received`/`healthy`/`age`/`rate` |
| `latencies[]` | `LatencyHealth` | 每通道 `message_age_seconds` |
| `processes[]` | `ProcessHealth` | `name`/`match`/`alive`/`pid`/`restart_hint` |
| `detail` | string | 聚合说明 |

`monitor.pb.txt` 里真实启用的监视器与阈值：

| 监视 | 关键配置 | 默认值 |
|---|---|---|
| 主机资源 | `enable_cpu_monitor` / `mem` / `hdd` / `net` | 全开；`gpu` 与 `ntp` 关闭 |
| 关键进程 | `critical_processes` | 5 个：monitor / planning / control / task / bridge |
| 通道 | `channel_watches` | `/cmd_vel` timeout 1.0 s；teleop goal/feedback 各 5.0 s |
| 延迟 | `latency_watches` | `/cmd_vel` max_age 0.5 s |
| MRM | `enable_mrm_handler` | false；`emergency_stop_on_error: true` |
| Prometheus | `prometheus_bind_address` | `0.0.0.0:9090`，前缀 `autonomy_system` |

两个阈值值得单独记：`/cmd_vel` 的通道超时是 1.0 秒，消息年龄上限是 0.5 秒。前者判「有没有在发」，
后者判「发的是不是新的」。0.5 秒的年龄上限意味着控制频率低于 2 Hz 就会被判为延迟不健康——对
20 Hz 的控制是宽裕的，对低频状态通道则不适用（所以 `channel_watches` 里 teleop 给的是 5 秒）。

$$
\text{healthy}(c)=\text{ever\_received}\ \wedge\ \text{age}(c)<\text{timeout}(c)\ \wedge\ \text{rate}(c)\ge\text{min\_rate}(c)
$$

`min_rate_hz` 在默认配置里都是 0，也就是只判「有没有」和「多旧」，不判「多快」。要判频率必须
显式设置。

## 急停的三条边界

急停是这套接口里语义最容易混淆的部分，三条边界必须分清：

| 操作 | 做了什么 | 没做什么 |
|---|---|---|
| `EmergencyStop` | 置锁存，命令立即被拒 | 不取消已在进行的目标 |
| `ClearEmergencyStop` | 解除锁存 | 不恢复旧目标，不重新下发 |
| `CancelAllGoals` | 取消全部活动目标、清槽位 | 不改锁存 |

第三行最容易混淆。`CancelAllGoals` 与 `ClearEmergencyStop` 解决两个不同问题：
前者是「把正在跑的都停掉」，后者是「允许再发命令」。急停之后要恢复工作，两步都要做。

解除被拒时会返回 `SYSTEM_ESTOP_CLEAR_DENIED`（2003）——典型原因是硬件急停按钮仍被按下，或
某个危险条件未消失。这个码与 `SYSTEM_ESTOP`（2001）不同：2001 是「当前处于急停」，2003 是
「请求解除但被拒绝」。

## 管理面

六个方法构成运维能力，全部需要「先清场」：

| 方法 | 关键字段 | 说明 |
|---|---|---|
| `RestartModule` | `module_name`、`reason` | 按 launch 名重启，如 `planning` |
| `GetProcessStatus` | — | 进程清单与存活状态 |
| `GetEventBundle` | `event_id`（空 = 最新） | 取事件包路径 |
| `StartOta` | `package_uri`、`package_type`、`prefer_delta` | 启动升级 |
| `GetOtaStatus` / `AbortOta` | — | 查询与中止 |
| `ApplyConfigPackage` | `package_uri`、`dry_run` | 下发配置，支持试运行 |

`ApplyConfigPackage` 的 `dry_run` 是这套接口里少见的「先验证再执行」设计：置真时只做校验与冲突
检查，不落盘。对现场批量改配置，这一步能避免把一批设备改坏。

`StartOta` 的 `package_type` 留空表示「自动判断」，`prefer_delta` 表示优先用差分包。两个字段配合
使用：明确知道包类型时直接给，不确定时留空让它自己选。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A[EmergencyStop] --> B[TaskMuxer 置锁存]
  B --> C[后续 TryAcquire 恒失败]
  D[ClearEmergencyStop] --> E[解锁存]
  E --> F[仍需重新下发目标]
  G[CancelAllGoals] --> H[CancelRegistry 全部钩子]
  H --> I[清槽位]
  J[GetHealth] --> K[StateHub + monitor]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class F,G entry
  class A,B,D,E,H,I,J process
  class K data
  class C failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`GetHealth` 的数据来自两条路径：主机与进程指标由 `monitor` 提供，任务与运动字段由桥接侧的
`StateHub` 在读取时叠加 `TaskMuxer` 的槽位信息。这也是为什么 `StateHub::GetSnapshot()` 必须返回
值拷贝——它合成的是「此刻」的状态，而不是上次推送的快照。

## 参数

RPC 侧参数很少，真正影响行为的是 `monitor.pb.txt`：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `enable_cpu_monitor` 等 | bool，全开（GPU/NTP 关） | 选择采集哪些主机指标 | 关掉后 `host` 字段缺项 |
| `critical_processes` | 5 条 | 必活进程清单 | 漏配时进程死了 `hazard_level` 仍为 OK |
| `channel_watches[].timeout_sec` | double，`/cmd_vel` 1.0 | 通道超时 | 过大时断流不告警 |
| `latency_watches[].max_age_sec` | double，`/cmd_vel` 0.5 | 消息年龄上限 | 过小会误报 |
| `enable_mrm_handler` | bool，false | 是否启用 MRM | 打开后异常时自动发零速 |
| `publish_health_snapshot` | bool，true | 发布健康快照供桥接读取 | 关闭后 `GetHealth` 无数据 |
| `prometheus_bind_address` | string，`0.0.0.0:9090` | 指标暴露地址 | 对外暴露需加访问控制 |

`publish_health_snapshot` 是桥接与 monitor 之间的隐式契约：桥接的 `GetHealth` 读的是 monitor 发布
的快照（配置项注释写的是 `health_snapshot_path`，路径为 `-` 时禁用）。把这一项关掉，RPC 不会报错，
只会一直返回空健康——排查时容易绕远路。

## 使用指南

标准停机与恢复：

```bash
grpcurl -plaintext -d '{"reason": "manual"}' localhost:5005 \
  automsgs.rpcs.system.SystemService/EmergencyStop
grpcurl -plaintext -d '{}' localhost:5005 \
  automsgs.rpcs.system.SystemService/ClearEmergencyStop
grpcurl -plaintext -d '{}' localhost:5005 \
  automsgs.rpcs.system.SystemService/CancelAllGoals
```

三步之后系统才真正回到「可以接受新目标」：锁存解除、旧目标清空、槽位释放。只做前两步，
新命令仍会因为槽位被占而返回 busy。

重启一个模块（先确认没有活动任务）：

```bash
grpcurl -plaintext -d '{"module_name": "planning", "reason": "stuck"}' localhost:5005 \
  automsgs.rpcs.system.SystemService/RestartModule
```

改配置先试运行：

```bash
grpcurl -plaintext -d '{"package_uri": "/data/cfg/v2", "dry_run": true}' localhost:5005 \
  automsgs.rpcs.system.SystemService/ApplyConfigPackage
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 急停后所有命令被拒 | 锁存未解 | `ClearEmergencyStop` |
| `ClearEmergencyStop` 返回 2003 | 硬件急停仍按下或条件未消失 | 先排除物理原因 |
| 解锁后仍 busy | 旧目标未清 | 补 `CancelAllGoals` |
| 解锁后车不动 | 旧目标已终止，需重新下发 | 属预期 |
| `GetHealth` 一直为空 | `publish_health_snapshot` 关闭 | 打开该开关 |
| 进程死了 `hazard_level` 仍 OK | 进程不在 `critical_processes` | 补进清单 |
| `RestartModule` 后任务丢失 | 重启前未清目标 | 先 `CancelAllGoals` |
| 升级卡住 | 包类型判断错 | 显式给 `package_type` |

## 小结

`SystemService` 的 17 个方法分三组：状态查询、安全、管理面。安全三件套的边界必须分清——
`EmergencyStop` 只锁存、`ClearEmergencyStop` 只解锁、`CancelAllGoals` 只清目标，恢复工作三步都要走。
健康模型由七个监视器汇成一个 `HazardLevel`，两个关键阈值是 `/cmd_vel` 的 1.0 秒超时与 0.5 秒
消息年龄。

## 延伸阅读

- 健康字段如何被查询：[查询接口](04_query_api.md)
- 急停在准入链上的位置：[双队列与准入](../grpc/02_dual_queue.md)
- 任务层如何清空与回收：[任务架构](../../17_Tasks/05_architecture.md)
- 监控聚合、急停锁与 OTA 状态机：[系统域：监控、安全与 OTA](../../05_Framework/15_system_domain.md)
- OTA 与系统模块：[系统模块概览](../../05_Framework/03_architecture.md)
