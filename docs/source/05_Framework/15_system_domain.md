# 系统域：监控、安全与 OTA

`autonomy/system` 是唯一一个「不产生机器人行为、只决定机器人能不能继续动」的域。默认行为是：
`autonomy.monitor` 每 1 秒采集一轮，把坏消息聚合成一个 `hazard` 等级；等级为 `ERROR` 且开了
`emergency_stop_on_error` 时，往 `/cmd_vel` 写一条零速并把急停标志落到文件；同时把触发时刻的
日志与快照打包成一份事件目录。OTA 是另一条独立链路，走双槽切换并只做一次尽力而为的健康检查。

本页讲这四个部件的判据、接口与参数，不重复讲 `autolink` 的通道语义（见[通信层](../03_Communication/00_guide.md)），
也不讲操作侧的排查顺序（见[系统监控](../18_Tools/05_monitor.md)）。

## 问题与适用场景

出问题时最怕两件事：一是「明明坏了但没人知道」，二是「知道了却还原不了现场」。前者靠监控与聚合，
后者靠事件打包。两者都需要一个不依赖业务进程的观察者，因此这一域是独立进程。

| 场景 | 结论 | 理由 |
|---|---|---|
| 现场长期无人值守 | 必开 channel / latency / hazard | 只有这三项能发现「进程活着但不发数据」 |
| 有远程运维平台 | 必开 `publish_health_snapshot` | Bridge 的 `GetHealth` 只认这一份快照 |
| 只做桌面开发 | 可只开 cpu / mem | 通道与延迟在单机调试里噪声大于信号 |
| 需要自动刹停 | 开 `enable_mrm_handler` | 它默认关闭，见下面的说明 |
| 需要灰度升级 | 用 OTA 双槽 | 切换失败时能退回旧槽 |

第三行与第四行是两处与直觉相反的默认值：`enable_mrm_handler` 在 `monitor.pb.txt` 里是 `false`，
也就是说默认配置下监控只报警、不刹停。

![监控循环、hazard 聚合与 OTA 双槽状态机](images/fig_system_domain.png)

左边是循环体与四个打包触发：快照、发布、处理重启请求、取一份快照，然后按四个条件决定要不要打包。
中间是聚合规则——三条观测各自给出一个等级，取最坏。右边是 OTA 的十个状态，`kHealthGating` 之后只有
两条出路：`kCommitted` 或 `kRollingBack`。

## 组件清单

| 组件 | 位置 | 职责 | 在默认配置下 |
|---|---|---|---|
| `MonitorRegistry` | `system/monitor` | 按 `enable_*` 装配 11 个采集器，统一 `CollectAll()` | 开 8 个 |
| `HazardMonitor` | `system/monitor/hazard_monitor` | 把通道与延迟的健康聚合成一个等级 | 开 |
| `MrmHandler` | `system/monitor/mrm_handler` | 等级为 `ERROR` 时写零速并上锁 | **关** |
| `SafetyLatch` | `system/safety` | 文件支撑的急停标志，跨进程共享 | 常驻 |
| `EventBundler` | `system/logging` | 把触发前后的日志与快照打成事件目录 | 常驻 |
| `OtaAgent` | `system/ota` | 双槽下载、校验、切换、健康门、回滚 | 独立进程 |
| `statistics` | `system/statistics` | 只有一份空的 `README.md` | 未实现 |

最后一行是这次核对时确认的事实：`statistics/` 下只有一个 0 字节的 `README.md`，没有任何源码。
把它当成「统计模块」去找会白费时间。

11 个采集器分别是 cpu、gpu、mem、hdd、net、ntp、process、voltage、channel、latency、hazard；
`monitor.pb.txt` 只打开了其中 8 个——cpu、mem、hdd、net、process 与 channel、latency、hazard；
gpu、ntp、voltage 三项是关闭的。

## 数学原理

`hazard` 不是平均值，是一次**取上确界**的折叠。把等级看成全序集
$\\{\\mathrm{OK} < \\mathrm{WARN} < \\mathrm{ERROR}\\}$，每条观测先映射成一个等级：

$$
l_i=\\begin{cases}
\\mathrm{ERROR}, & \\text{通道曾收到数据且当前不健康}\\\\
\\mathrm{WARN}, & \\text{通道从未收到数据，且名字含 cmd\\_vel}\\\\
\\mathrm{ERROR}, & \\text{延迟曾收到数据且当前不健康}\\\\
\\mathrm{OK}, & \\text{其余}
\\end{cases}
$$

最终等级是所有观测的上确界：

$$
H=\\bigvee_i l_i=\\max_i l_i
$$

这个折叠满足结合律与幂等性，所以采集顺序不影响结果，重复采集也不改变结论。代价是它**不可比较**：
一条 `ERROR` 会盖掉另外九条 `WARN`，日志里只会看到最坏的那一项，要定位还得回去看各通道的明细。

第四条有一个容易忽略的空档：一个从未收到过数据、名字里也不含 `cmd_vel` 的通道，既不报 `WARN`
也不报 `ERROR`，它对 `H` 的贡献是 `OK`。换句话说，**新增一条从来没发过数据的通道不会让系统变红**；
能变红的只有「发过但断了」和「延迟超标」。

刹停是一个电平触发的动作，不是一个状态：

$$
\\text{stop}\\iff \\texttt{emergency\\_stop\\_on\\_error}\\ \\wedge\\ (H=\\mathrm{ERROR})
$$

触发后写零速、把 `SafetyLatch` 置为已锁，并带上原因字符串 `mrm_hazard_error`。锁是**单调**的：
代码里只有 `SetLatched(true, …)`，清除走 Bridge 的急停清除接口，因此 `H` 恢复成 `OK` 也不会自动解锁。

事件打包受冷却期约束，$t_{\\text{last}}$ 是上一次成功打包的时刻：

$$
\\text{bundle}(t)\\iff t-t_{\\text{last}}\\ge 60\\ \\text{s}
$$

默认 `window_before_s = 60`、`window_after_s = 0`：只打包触发**之前**一分钟的日志，触发之后不再追加。

OTA 的健康门是一个「尽力而为」的单次检查，不是带时限的观察窗：

$$
\\text{commit}\\iff \\text{读到的快照}\\notin\\{\\mathrm{ERROR},\\ \\text{急停已锁}\\}
$$

`health_gate_sec`（默认 45）只被读进 `OtaOptions` 并在状态里记录，当前实现**没有用它等待**——
`kHealthGating` 是瞬时完成的。这一点直接决定验收方式：不能指望「等 45 秒看它自己回滚」，
要在切换后立刻用 `GetOtaStatus` 读状态。

## 数据流与接口

| 环节 | 输入 | 输出 | 说明 |
|---|---|---|---|
| 采集 | 主机指标、`/cmd_vel` 等被监视通道 | 各采集器内部状态 | 通道名与超时来自 `channel_watches` |
| 聚合 | channel / latency 快照 | `HazardLevel` | 每轮重算，不做滑动平均 |
| 快照 | 全部采集器 | `SystemHealth` | `publish_health_snapshot` 为真时发布 |
| 刹停 | `H` | `/cmd_vel` 零速 + 锁文件 | 只在 `enable_mrm_handler` 为真时 |
| 打包 | 触发原因 + 快照 | 事件目录 | 返回事件 id，冷却期内返回空 |
| OTA | `StartOtaRequest` | `StartOtaResponse` / `GetOtaStatusResponse` | 状态持久化在 `state.json` |

零速消息是一条默认构造的 `TwistStamped`：线速度与角速度都没赋值（即全零），`frame_id` 写死
`base_link`，时间戳取当时。它**不带终止标志**，下游靠「速度为零」判断，而不是靠某个状态位。

## 参数

主机与通道侧来自 `system/conf/monitor.pb.txt`，OTA 侧来自 `system/conf/ota.pb.txt` 与
`system/proto/ota_options.proto`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `collect_interval_sec` | double，1.0 | 采集周期 | 调小只增加 CPU 占用，不提高发现速度的下限 |
| `channel_watches[].timeout_sec` | double，`/cmd_vel` 为 1.0，teleop 两路为 5.0 | 多久没数据算不健康 | 小于正常帧间隔时误报 |
| `channel_watches[].min_rate_hz` | double，0.0 | 最低频率，0 表示不判 | 设为大于实际帧率时永久不健康 |
| `latency_watches[].max_age_sec` | double，`/cmd_vel` 为 0.5 | 消息年龄上限 | 小于一个控制周期时持续报 `ERROR` |
| `enable_mrm_handler` | bool，缺少时 false | 是否在 `ERROR` 时刹停 | 保持 false 时监控只报警、机器人继续动 |
| `mrm.cmd_vel_channel` | string，`/cmd_vel` | 刹车指令写到哪 | 与控制链实际订阅的通道不一致时刹不住 |
| `mrm.emergency_stop_on_error` | bool，true | `ERROR` 是否触发刹停 | 关掉后 `MrmHandler` 完全不动作 |
| `enable_prometheus` | bool，true | 是否注册 Prometheus 指标 | 需要编译时 `BUILD_PROMETHEUS=ON`，否则指标被编译掉 |
| `prometheus_bind_address` | string，`0.0.0.0:9090` | 抓取端点 | 暴露到公网等于公开主机指标 |
| `publish_health_snapshot` | bool，true | 是否发布健康快照 | 关掉后 Bridge 的 `GetHealth` 读到的是旧数据 |
| `OtaOptions.health_gate_sec` | int，45 | 记录在状态里的门控时长 | 当前实现不按它等待，设大也不会更稳 |
| `OtaOptions.delta_fallback_to_full` | bool，true | 增量包失败时回落全量 | 关掉后增量包一旦失败即整体失败 |
| `OtaOptions.allow_start_when_hazard` | bool，false | 允许在急停或 `ERROR` 时开始升级 | 打开后可能在故障车上换版本 |
| `OtaOptions.require_signature` | bool，false | 是否校验升级包签名 | **没有读取点**：打开也不校验 |

`enable_prometheus` 这一行值得单独说：配置里是 `true`，但 `BUILD_PROMETHEUS` 编译开关默认 `OFF`，
所以默认构建出来的二进制里指标注册是空实现（`#if defined(USE_PROMETHEUS)` 整段被跳过）。
「配了但看不到指标」通常就是这里，而不是抓取配置的问题。

## 使用指南

按「先确认它在跑，再确认它看得见，最后确认它会动手」三步验：

| 步 | 命令 | 期望 |
|---|---|---|
| 1 | `autonomy.monitor --conf=monitor.pb.txt` | 日志出现 `monitor_main running` |
| 2 | 断开一路被监视通道，等 `timeout_sec` | 快照里该通道 `healthy=false`，`hazard` 升到 `ERROR` |
| 3 | 开 `enable_mrm_handler` 后重复第 2 步 | `/cmd_vel` 上出现零速，锁文件内容以 `1` 开头 |

第 3 步要改配置重启才会生效，`MrmHandler` 不在运行期重载。验证锁文件用
`cat "$AUTONOMY_SAFETY_LATCH_PATH"`（未设置时在 `$XDG_RUNTIME_DIR` 或 `$HOME/.autonomy/runtime` 下），
第一行是 `1`，第二行是原因。

打包是否成功，看 `$HOME/.autonomy/log/events/` 下有没有新目录；`log_root` 留空时就是这个路径。
冷却期 60 秒内重复触发不会产生第二个目录——这是「事件只留一份」的取舍，不是打包失败。

OTA 的最小验证顺序是：`StartOta` 拿到状态 → 轮询 `GetOtaStatus` 看 `state` 与 `progress` →
切换后立刻再读一次，确认是 `kCommitted` 还是 `kRollingBack`。不要依赖 `health_gate_sec` 去等。

三步对应三条命令：

```bash
# 1 启动监控
autonomy.monitor --conf=monitor.pb.txt
# 2 看健康快照文件（路径随 XDG_RUNTIME_DIR 变）
cat "$XDG_RUNTIME_DIR/autonomy/health_snapshot.pb" 2>/dev/null || \
  cat "$HOME/.autonomy/runtime/health_snapshot.pb"
# 3 看刹车锁存：第一行 1 表示已触发，第二行是原因
cat "$AUTONOMY_SAFETY_LATCH_PATH"
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `hazard` 一直是 `OK`，但通道确实断了 | 该通道从未收到过数据，且名字不含 `cmd_vel` | 把通道加进 `channel_watches`，并先确认它发过一次 |
| `hazard` 报 `ERROR`，却没有任何东西停下 | `enable_mrm_handler` 默认 false | 打开它并重启 monitor |
| 刹停指令发了，车还在走 | `mrm.cmd_vel_channel` 与控制链订阅的通道不一致 | 两边对齐到同一个名字 |
| 解除了故障，车仍然不动 | 锁是单调的，`H` 恢复不解锁 | 走 Bridge 的急停清除接口 |
| 事件目录只有一个，后续触发没打包 | 60 秒冷却期 | 等冷却，或改 `cooldown_s` |
| 事件目录里没有触发后的日志 | `window_after_s` 默认 0 | 需要事后片段就把窗口调大 |
| 升完级进程没重启 | OTA 只写 `restart_required` 提示文件 | 由 launch 或 systemd 侧消费这个提示 |
| 升级后没有回滚 | 健康门只读一次快照，且要求快照里已是 `ERROR` | 切换后立刻查状态，失败要手工切槽 |

## 小结

这一域用三个判断撑起「能不能继续动」：`hazard` 取最坏而不是平均、刹停是电平触发且锁单调、
事件打包带 60 秒冷却。三个默认值要记牢——`enable_mrm_handler` 为假、`health_gate_sec` 不参与等待、
`statistics` 没有实现。把它们当成已生效，就会在验收时得出错误结论。

## 延伸阅读

- 操作侧排查顺序：[系统监控](../18_Tools/05_monitor.md)
- 对外健康与急停接口：[系统 RPC](../15_Bridge/rpcs/06_system_api.md)
- 急停之上的命令门控：[几何安全](12_geometry_safety.md)

接下来读：[框架综述](16_survey.md)。
