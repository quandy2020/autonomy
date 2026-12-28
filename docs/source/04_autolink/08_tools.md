# autolink 工具

一个二进制 `autolink` 带 12 个子命令，覆盖观测、触发与改变三类动作。先看、再调、最后发。

## 三类命令

![十二个子命令按风险分三组：观测可随意重复，触发只做一次，改变会留状态](../03_autonomy/tools/images/fig_cli_tree.png)

| 类别 | 命令 | 风险 |
|---|---|---|
| 观测 | `channel`、`node`、`service`、`action`、`doctor`、`performance` | 只读，可重复 |
| 触发 | `param`、`service call`、`action send_goal` | 单次副作用 |
| 改变 | `launch`、`recorder`、`bridge`、`monitor`、`completion` | 影响进程或文件 |

## 观测

`channel` 是使用频率最高的一组，7 个子命令：

| 子命令 | 参数 | 回答什么 |
|---|---|---|
| `list` | `-v/--verbose` | 有哪些通道 |
| `type` | 通道名 | 消息类型 |
| `info` | 通道名，或 `-a/--all` | 谁在读、谁在写 |
| `echo` | `--once`，`-n/--times` | 内容 |
| `hz` | `-w/--window` | 每秒多少条 |
| `bw` | `-w/--window` | 每秒多少字节 |
| `pub` | JSON，`--type`、`--rate`、`--times` | 手工注入消息 |

`hz` 与 `bw` 一起看。频率正常但带宽异常，说明消息尺寸不对；带宽正常但频率低，说明上游在丢帧。

`node list` / `node info` 看进程。`service list` / `action list` 看可调用对象。`doctor` 做运行时自检。

## 触发

参数是运行期可改的状态，3 个子命令，都要显式给出节点名：

```bash
autolink param list /controller_server
autolink param get  /controller_server controller_frequency
autolink param set  /controller_server controller_frequency 20
```

`param set` 只改内存，不改配置文件。重启后回到配置里的值。

```bash
autolink service call /compute_path_to_pose \
  '{"goal": {"pose": {"position": {"x": 2.0, "y": 0.0}}}}' \
  --type automsgs.actions.ComputePathToPoseAction.Goal --timeout 5

autolink action send_goal /follow_path \
  '{"controller_id": "graceful_controller"}' \
  --type automsgs.actions.FollowPathAction.Goal
```

`--timeout` 只影响客户端等待，不会中断服务端已经开始的执行。

## 改变

| 命令 | 子命令 | 说明 |
|---|---|---|
| `launch` | `start`、`stop`、`list` | 按 launch 文件起停 |
| `recorder` | `record`、`play`、`split`、`recover`、`info` | 录制与回放 |
| `bridge` | — | WebSocket 桥 |
| `monitor` | — | 交互式拓扑监视 |
| `completion` | `bash`、`zsh` | 输出补全脚本 |

停进程用 `launch stop`，不要直接 `kill`。直接杀会让录制文件缺少索引。

```bash
eval "$(autolink completion bash)"
```

## performance

`performance` 读 `/proc` 与 `/sys`，不创建 autolink 节点。非 Linux 直接报错退出。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-i/--interval` | double，5.0 秒 | 采样周期 | 小于 1 秒时差值噪声变大 |
| `-n/--count` | int，0 | 采样次数；0 表示一直采到 Ctrl-C | 负数被 CLI 拒绝 |
| `-t/--top` | int，8 | 热进程条数；0 关闭进程表 | 条数过大时每拍刷屏 |
| `--json` | 开关，关 | 打印最近 20 个样本的滚动窗口 JSON | 是整窗 JSON，不是逐行 |
| `-o/--dump` | 路径，空 | 每个窗口追加一行 JSON | 重跑会接在旧文件后面 |
| `--png` | 路径，空 | 每个样本覆盖写仪表盘 PNG | 目录不存在不会创建 |
| `--dumps` | 目录，空 | 进程 dump 目录 | 缺省依次取 `AUTOLINK_PERF_DUMPS`、`/apollo/dumps`、`dumps` |
| `-p/--process` | 字符串，可重复 | 按进程名过滤 | 只影响进程表 |

```bash
autolink performance -i 2 -n 12 -p autonomy --json -o /tmp/perf.jsonl
```

## 使用指南

没有任何业务进程时，`channel list` 仍会打印 `/autolink/rosout`，那是 CLI 自己的节点。看不到业务通道，说明没有别的进程在发布。

```bash
autolink doctor
autolink node list
autolink channel list -v
autolink channel hz /scan
autolink channel echo /scan --once
autolink channel info /plan
autolink channel pub /cmd_vel '{"linear": {"x": 0.1}}'
```

`doctor` 输出分三段：环境变量、拓扑计数、结论。没有设置 `AUTOLINK_IP` 时会出现 `Tips: AUTOLINK_IP should be a real NIC when using SHM`。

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

`channel pub` 缺省 1 Hz、1 条。`info` 能看出有没有订阅者。没有订阅者时，上游可能因 `HasReader()` 为假而跳过昂贵计算。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `channel list` 只有 `/autolink/rosout` | 没有其它进程在发布 | `node list` 看进程 |
| `echo` 无输出 | 通道名错或类型不符 | `channel type` 核对 |
| `hz` 显示 0 | 有发布者但没数据 | 看上游节点状态 |
| `param set` 后重启失效 | 只改内存 | 同步改 `*.pb.txt` |
| `service call` 返回 OK 但业务失败 | 只读了传输状态 | 检查响应体错误码 |
| `launch stop` 后端口仍占用 | 子进程未退出 | `launch list` 确认 |

下一章：[消息定义指南](../05_automsgs/00_guide.md)。
