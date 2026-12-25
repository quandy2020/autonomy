# autolink 工具

命令行工具是与运行系统对话的最短路径。一个二进制 `autolink` 带 12 个子命令，覆盖观测、触发
与状态改变三类动作。本页按「先看、再调、最后发」的顺序给出真实命令与参数。

## 问题与适用场景

调一个机器人系统需要回答的问题按顺序是：有没有数据、谁在发、发得多快、内容对不对、能不能
改。前四个是只读操作，可以随意重复；第五个会改变系统状态，需要先确认对象。命令行的分组正
对应这个顺序，从左到右风险递增。

![十二个子命令按风险分三组：观测可随意重复，触发只做一次，改变会留状态](images/fig_cli_tree.png)

| 类别 | 命令 | 风险 |
|---|---|---|
| 观测 | `channel`、`node`、`service`、`action`、`doctor`、`performance` | 只读，可重复 |
| 触发 | `param`、`service call`、`action send_goal` | 单次副作用 |
| 改变 | `launch`、`recorder`、`bridge`、`monitor`、`completion` | 影响进程或文件 |

## 观测

`channel` 是使用频率最高的一组，7 个子命令各回答一个问题：

| 子命令 | 参数 | 回答什么 |
|---|---|---|
| `list` | `-v/--verbose` 显示类型 | 有哪些通道 |
| `type` | `channel`（必填） | 这个消息是什么类型 |
| `info` | `channel`，或 `-a/--all` | 谁在读、谁在写、队列深度 |
| `echo` | `channel`，`--once`，`-n/--times` | 内容长什么样 |
| `hz` | `channel`，`-w/--window` 窗口长度 | 每秒多少条 |
| `bw` | `channel`，`-w/--window` 窗口长度 | 每秒多少字节 |
| `pub` | `channel`、`json`（必填），`--type`、`--descriptor-set`、`--rate`、`--times` | 手工注入一条/一串消息 |

`hz` 与 `bw` 要一起看。频率正常但带宽异常，说明消息尺寸不对（例如点云点数配置错了）；
带宽正常但频率低，说明上游在丢帧。

`node list` 与 `node info` 看进程粒度；`service list` 与 `action list` 看有哪些可调用对象；
`doctor` 做一次运行时自检（初始化状态、共享内存、插件路径等）。

## 触发

参数是运行期可改的状态，3 个子命令都需要显式给出节点名：

```bash
autolink param list /controller_server
autolink param get  /controller_server controller_frequency
autolink param set  /controller_server controller_frequency 20
```

`param set` 只改运行期内存值，不改配置文件。进程重启后回到配置里的值——这一点在「改了不生效」
类问题里经常被忽略。

服务调用与动作下发都需要 JSON 与类型：

```bash
autolink service call /compute_path_to_pose \\
  '{"goal": {"pose": {"position": {"x": 2.0, "y": 0.0}}}}' \\
  --type automsgs.actions.ComputePathToPoseAction.Goal --timeout 5

autolink action send_goal /follow_path \\
  '{"controller_id": "graceful_controller"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

`--type` 指向 protobuf 类型全名，`--descriptor-set` 用于类型不在已加载描述符集里的情况。
`--timeout` 只影响客户端等待，不会中断服务端已经开始的执行。

## 改变

| 命令 | 子命令 | 说明 |
|---|---|---|
| `launch` | `start`、`stop`、`list` | 按 launch 文件起停模块 |
| `recorder` | `record`、`play`、`split`、`recover`、`info` | 录制与回放 |
| `bridge` | — | WebSocket 桥，供浏览器端接入 |
| `monitor` | — | 交互式拓扑监视 |
| `completion` | `bash`、`zsh` | 输出补全脚本 |

`launch start` 起的是后台进程，`launch list` 能看到正在跑的模块；停的时候用 `launch stop`，
不要直接 `kill`——直接杀进程会跳过正常关闭流程，录制文件会缺少索引。

补全脚本建议一次性装上：

```bash
eval "$(autolink completion bash)"        # 当前 shell 生效
```

装上之后 `autolink channel <TAB>` 会列出所有正在发布的通道名，比手敲快得多。

## 采样：performance

前 11 个子命令看拓扑与消息流，`performance` 看主机负载：CPU、GPU、内存、块设备、网卡与逐进程
占用。它只读 Linux 的 `/proc` 与 `/sys`，不创建 autolink 节点，机器人没启动也能采；非 Linux 直接报错退出。

| 采样项 | 来源 | 说明 |
|---|---|---|
| CPU | `/proc/stat` | 全核占用百分比 |
| 内存 | `/proc/meminfo` | 已用 MB |
| GPU | `/sys/devices/gpu.0/load` 或 `nvidia-smi` | 占用百分比；没有设备时记 0 |
| 块设备 | `/proc/diskstats` | 每盘 `r/s`、`w/s`、`rkB/s`、`wkB/s`、`r_await`、`w_await`、`aqu-sz` |
| 网络 | `/proc/net/dev` | 每网卡 `rxkB/s`、`txkB/s`、`%ifutil` |
| 进程 | `/proc/<pid>` | 单核 CPU、内存、读写、GPU 显存、网络收发 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-i/--interval` | double，5.0 秒 | 采样周期 | 小于 1 秒时差值噪声变大；非正数被 CLI 拒绝 |
| `-n/--count` | int，0 | 采样次数；0 表示一直采到 Ctrl-C | 负数被 CLI 拒绝 |
| `-t/--top` | int，8 | 热进程条数；0 关闭进程表 | 条数过大时每拍刷屏 |
| `--json` | 开关，关 | 打印最近 20 个样本的滚动窗口 JSON | 是整窗 JSON，不是逐行输出 |
| `-o/--dump` | 路径，空 | 每个窗口追加一行 JSON | 追加打开，重跑会接在旧文件后面 |
| `--png` | 路径，空 | 每个样本覆盖写一张仪表盘 PNG；以目录结尾时写 `performance.png` | 目录不存在不会创建，写失败即退出 |
| `--dumps` | 目录，空 | `*.system.data` 进程 dump 所在目录 | 缺省依次取 `AUTOLINK_PERF_DUMPS`、`/apollo/dumps`、当前目录 `dumps`；都没有就不看 dump |
| `-p/--process` | 字符串，可重复 | 按进程名（comm 或 cmdline）子串过滤 | 只影响进程表，整机指标仍按全机算 |

示例：每 2 秒采一次，共 12 次，只看 `autonomy` 进程，同时落一份 JSON 行。

```bash
autolink performance -i 2 -n 12 -p autonomy --json -o /tmp/perf.jsonl
```

## 常用参数速查

下表是实际 `--help` 输出里的参数，按使用频率排序。位置参数必填的已标注。

| 命令 | 常用参数 | 默认值 | 说明 |
|---|---|---|---|
| `recorder record` | `-o/--output`、`-a/--all` | 无、关 | 输出文件；`-a` 录全部通道 |
| `recorder record` | `-c/--white-channel`、`-k/--black-channel` | 空 | 白名单与黑名单，均可重复 |
| `recorder record` | `-i/--segment-interval` | 由实现定 | 分段间隔，秒 |
| `recorder play` | `-f/--files`（必填）、`-r/--rate` | 无、1.0 | 输入文件与回放倍率 |
| `recorder play` | `-l/--loop`、`-s/--start`、`-b/--begin`、`-e/--end` | 关、0 | 循环、起点偏移与时间窗 |
| `service call` | `--type`、`--timeout` | 空、由实现定 | 请求类型与超时秒数 |
| `action send_goal` | `--type`、`--descriptor-set` | 空 | 目标类型与外部描述符集 |
| `launch start` | 位置参数 `file` | 可省略 | 省略时按默认 launch 文件启动 |

`json` 在 `service call` 与 `action send_goal` 里都可以省略，省略即空对象。`--descriptor-set` 只在
类型不在已加载描述符集里时才需要，常规使用不必带。

## 数据流与接口

命令与运行时之间没有中间层：每个子命令都直接创建 autolink 节点、订阅或发布，做完即退出。
因此有一个前提——**运行时必须已经初始化**（`autolink` 的共享内存与发现服务已就绪），否则
命令会看到空列表。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[autolink CLI] --> B[创建节点]
  B --> C[发现：通道/节点/服务/动作]
  C --> D[订阅或发布]
  D --> E[打印或退出]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D entry
  class B,E process
  class C data
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

实测：在没有任何业务进程时，`channel list` 仍会打印 `channels=1` 与 `/autolink/rosout`——那是 CLI
自己创建的节点。所以「看不到业务通道」说明没有别的进程在发布；连 `rosout` 都没有，才是发现层没起来。

`doctor` 的输出分三段：环境变量、拓扑计数、结论。没有设置 `AUTOLINK_IP` 时它会给出
`Tips: AUTOLINK_IP should be a real NIC when using SHM`，提示共享内存发现可能不完整。

```text
=== Environment ===
AUTOLINK_DOMAIN_ID=<unset>
AUTOLINK_IP=<unset>
=== Topology (after --wait) ===
channels=1
nodes=1
=== Summary ===
OK: Autolink initialized (local INTRA/SHM transport)
```

## 使用指南

一个典型的排查序列，从粗到细：

```text
1. autolink doctor                    环境是否就绪
2. autolink node list                 进程是否在
3. autolink channel list -v           有哪些通道与类型
4. autolink channel hz /scan          频率是否正常
5. autolink channel echo /scan --once 内容是否合理
6. autolink channel info /plan        谁在发、谁在读
```

第 6 步能直接看出「有没有订阅者」。没有订阅者时，上游可能跳过了昂贵计算（`HasReader()` 为
假时的常见优化），表现为「通道有频率但下游无数据」。

要临时注入一条消息验证下游，用 `channel pub`：

```bash
autolink channel pub /cmd_vel '{"linear": {"x": 0.1}}'   # 缺省 1 Hz、1 条
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `channel list` 只有 `/autolink/rosout` | 没有其它进程在发布 | 用 `node list` 看进程 |
| `echo` 无输出 | 通道名错，或类型与声明不符 | 用 `channel type` 核对 |
| `hz` 显示 0 | 有发布者但没数据 | 看上游节点状态 |
| `param set` 后重启失效 | 只改内存不改配置文件 | 同步修改 `*.pb.txt` |
| `service call` 返回 OK 但业务失败 | 只读了传输状态 | 检查响应体里的错误码 |
| `action send_goal` 立即失败 | 目标与服务端前置条件不符 | 看返回的错误码 |
| `launch stop` 后端口仍占用 | 子进程未退出 | 用 `launch list` 确认，必要时查进程 |

## 小结

12 个子命令按风险分成三组：观测、触发、改变。日常排查的主力是 `channel` 这一组，七个
子命令分别回答「有没有、是什么、谁在用、什么内容、多快、多大、能不能塞一条」。`param set`
只改内存、`launch` 才是起停进程，这两条边界要分清。

## 延伸阅读

- 通道的订阅语义：[通道](../03_Communication/03_channel.md)
- 动作的下发与取消：[动作](../03_Communication/05_action.md)
- 录制文件的格式：[录制与回放](04_rosbag.md)
- 节点与执行器：[节点](../03_Communication/02_node.md)

接下来读：[Docker 脚本](07_docker_scripts.md)。
