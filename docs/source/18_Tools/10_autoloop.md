# 数据闭环（autoloop）

默认行为：`autoloop.recorder` 旁路订阅通道，按触发把一段数据写成 episode；缺版本四元组的 episode
直接进诊断队列，不进训练。录制进程不发布控制话题，超速只闩安全锁，制动由既有监控负责。

本页范围：L1–L6 分层、机上与云端职责、准入规则、产物结构与常用子命令。录制进程在整机里的位置见
[多进程栈](../04_Running/03_autonomy_process.md)，证据回放面板见[可视化概览](../13_Visualization/01_overview.md)。

## 端云两半

![旁路采集在左上，云端流水线绕一圈，模型经 model_sync 回到机上](images/fig_autoloop_loop.png)

| 侧 | 目录 | 职责 |
|---|---|---|
| 机上 | `robot/recorder/` | L1–L6 证据链进程 `autoloop.recorder` |
| 机上 | `robot/data_agent/` | 环形缓冲、触发、快照、上传队列、闩锁 |
| 机上 | `robot/model_sync/` | 拉取模型、原子切换 `current` |
| 机上 | `robot/bringup/` | recorder / data_agent / system 三套 launch |
| 云端 | `cloud/` | 入库、转换、治理、数据集、训练、发布、诊断、可观测、仿真 |

云端 9 个模块串成一条流水线，每个模块都有独立目录与入口；训练是离线步骤，不在采集热路径上。

## L1–L6 分层

| 层 | 模块 | 做什么 |
|---|---|---|
| L1 | `subscriber`、`rolling_buffer`、`trigger`、`mcap_writer` | 旁路订阅原始字节，滚动缓冲，触发落盘 |
| L2 | `event_graph`、`root_cause` | 事件图与根因卡片，支持重跑 |
| L3 | `bt_attribution` | 把失败定位到行为树节点 |
| L4 | `hash_chain`、`safety_monitor` | 哈希链与只闩锁的安全进程 |
| L5 | `metrics` | 机队指标：MPS/MPD、尾部、机上 `gate/latest.json`（运行时产物，不在仓库里） |
| L6 | `replay`、`player` | 开环、中栈、传感器注入与 HIL 回放 |

边侧还有两个动作：`convert` 把 MCAP 转成 LeRobot v2.1 JSONL，`upload` 按 manifest 拷贝到投递目录。

## 三个不变量

| 不变量 | 含义 | 违反的后果 |
|---|---|---|
| 旁路 | `RawMessage` + `BEST_EFFORT` + `KEEP_LAST`，不发布控制话题 | 采集抖动会传进控制回路 |
| 准入 | 四元组任一为空即 `admitted=false` | 无法复现的数据混进训练 |
| 安全 | L4 只置位 `SafetyLatch` | 两处同时制动会互相打架 |

四元组是 `policy_version` / `env_version` / `git_sha` / `seed`。缺任一项的 episode 不是被丢弃，而是
进 `diagnostics/`——现场仍可追查，只是不能作为训练或正式回放的输入。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  CH["通道"] -->|RawMessage| RB["rolling_buffer"]
  RB -->|trigger| EP["episode.mcap"]
  CH --> SC["sidecar.pb / sidecar.json"]
  EP --> UP["上传"]
  SC --> UP
  UP --> DB["入库：哈希 + 四元组"]
  DB --> CV["转换：MCAP → LeRobot"]
  CV --> GV["治理：成功 / 失败 / 诊断 / 人审"]
  GV --> DS["数据集"]
  DS --> TR["训练"]
  TR --> PB["发布"]
  PB --> MS["model_sync 原子切 current"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class RB,UP,DB,TR,PB,MS process
  class CH,EP,SC,CV,DS data
  class GV failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

入库时校验哈希与四元组，转换后按成功、失败、诊断分流，人审通过才进数据集。回灌由 `model_sync`
完成，切换是原子的：要么全用旧版，要么全用新版，不会出现半新半旧。

## 产物

| 文件 | 内容 |
|---|---|
| `episodes/<id>.mcap` | 追加写的录制容器，崩溃可恢复 |
| `<id>.sidecar.pb` / `.json` | 事件图、BT 归因、观测索引 |
| `<id>.manifest.json` | 分片、哈希与上传清单 |
| `<id>.overlay.json` | 录制与回放的对比结果 |
| `diagnostics/` | 四元组不全或校验失败的数据 |

sidecar 里的观测必须绑定 `evidence_node_id`，没有绑定就不能进 L2 事件图——这是「观察」与「证据」的
分界。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `output_dir` | string，空 | 产物根目录 | 为空时取 `AUTOLOOP_RECORD_ROOT`，未设则 `$HOME/.autoloop/records` |
| `buffer_sec` | double，30 | 触发前的滚动窗口 | 太短录不到前因，太长占内存 |
| `full_dump` | bool，false | 整个会话写单个 MCAP | 打开后体积按会话时长增长 |
| `flush_period_sec` | double，1.0 | 全量模式下刷盘周期 | 过大时崩溃丢更多数据 |
| `localization_quality_floor` | double，0.3 | 定位质量下限，低于即触发任务失败 | 过高会把正常抖动判成失败 |
| `require_version_tuple` | bool，配置决定 | 强制四元组非空 | 打开后本地调试数据会全部进诊断 |

通道清单在 `channels {}` 里逐条声明，`timeout_sec` 决定该通道多久没数据算断流；`depth` 与 `queue`
写 0 时按频率给出启发式值，仍然是 `BEST_EFFORT`。

## 使用指南

```bash
autoloop.recorder --conf=recorder.pb.txt              # 按触发录制
autoloop.recorder --conf=recorder.pb.txt --full-dump  # 整段会话录制
autoloop.recorder safety --conf=recorder.pb.txt       # 独立安全进程
autoloop.recorder verify-chain -i ~/.autonomy/records/safety/chain.bin
autoloop.recorder gate -d ~/.autonomy/records        # 机队指标门禁
autoloop.recorder convert -i ep.mcap -o /tmp/lerobot --fps 10
```

回放按精度选档，优先级 `--hil` > `--sensors-only` > `--profile`：

```bash
autoloop.recorder replay -i ep.mcap -r 1 --profile open_loop
autoloop.recorder replay -i ep.mcap --profile mid_stack
autoloop.recorder replay -i ep.mcap --hil
```

`open_loop` 只比对动作，`mid_stack` 让规划与控制一起跑，`--hil` 以 1 倍速接硬件。跑完用 `verdict`
生成 overlay，再用 `pipeline` 串完整条 L1→L6。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 数据进了 `diagnostics/` | 四元组不全或哈希不符 | 补齐版本信息，确认是否本地调试数据 |
| 崩溃后 MCAP 打不开 | 写入中断 | 用 `RecoverMcap` 恢复 |
| 只录到触发后片段 | `full_dump` 未开 | 开会话级录制或调大 `buffer_sec` |
| 安全进程不刹车 | L4 只闩锁 | 制动由 monitor 的 MRM 负责，查闩锁是否置位 |
| 观测进不了事件图 | 缺 `evidence_node_id` | 写回时绑定节点 id |
| 回放精度不符预期 | 档位优先级记错 | 三者只生效一个，按优先级取最高 |

## 小结

数据闭环的价值在「可复现」：旁路采集不干扰控制，四元组把每条数据钉在具体版本上，L2–L6 把失败
定位到节点并用回放验证。安全边界是只闩锁，制动交给既有监控。

## 延伸阅读

- 录制进程在整机中的位置：[多进程栈](../04_Running/03_autonomy_process.md)
- 数据集发布到定位后端：[数据集发布](08_datasets.md)
- 周边包依赖关系：[周边包入口](09_ecosystem.md)

接下来读：[实验与评测平台（benchmark）](11_benchmark.md)。
