# 运行故障排查

运行期故障的共同点是「进程在，但系统不工作」。本页按现象组织，每条给出判断依据与处理方向，避免
从头重读整章。

## 问题与适用场景

启动阶段的错误会留下日志，运行期的错误往往什么都不留：进程健康、CPU 不高、日志干净，只是不动。
这类问题只能靠「按层验证」定位，而不是读代码。先把现象归到进程、数据、行为、资源四类，再查对应表。

| 现象类别 | 典型描述 | 查表 |
|---|---|---|
| 进程类 | 起不来、反复重启、节点不在拓扑 | 进程类 |
| 数据类 | 通道空、无写者、抖动、频率低 | 数据类 |
| 行为类 | 有目标无轨迹、有轨迹不动、自己动 | 行为类 |
| 资源类 | 启动慢、内存涨、CPU 满、线程多 | 资源类 |

## 先做三件事

```bash
autolink node list
autolink doctor
autolink channel list -v | head
```

三条给出拓扑、自检结论与通道清单。`doctor` 的输出分三段：`Environment`（`AUTOLINK_DOMAIN_ID`、
`AUTOLINK_IP`）、`Topology`（`channels=` 与 `nodes=` 两个计数）、`Summary`（含提示：用共享内存时
`AUTOLINK_IP` 应是真实网卡地址，而不是回环）。

`nodes=0` 而进程明明在跑，通常意味着它们不在同一个拓扑域——两台机器或两个容器用了不同的
`AUTOLINK_DOMAIN_ID`（默认 80），或 `AUTOLINK_IP` 指向了不可达地址。

## 四步定位

![四步定位的顺序：进程、通道、频率、行为，答否即停](images/fig_triage_tree.png)

每一步只回答一个是非问题，答「否」就地处理。跳步会把原因和现象混在一起：比如跳过进程层直接看
频率，看到 0 Hz 也无从判断是「没发布」还是「发布了但没人订阅」。

## 进程类

| 现象 | 判断依据 | 处理 |
|---|---|---|
| 进程反复重启 | 启动输出里多次出现同一模块的启动行 | 看该进程首条错误，通常是配置缺失 |
| 达到重启上限后停止 | 输出提示上限（系统栈为 3） | 修根因后再启动，不要提高上限 |
| 节点不在拓扑里 | `node list` 无该项 | 进程未完成初始化，或 `Init` 后未 `Observe` |
| 同名节点出现两次 | 列表重复 | 停了重复的启动文件（见[多进程栈](03_autonomy_process.md)） |

重启上限是保护机制：无限重启会刷满日志并掩盖根因。达到上限时进程停住，反而便于看首条错误。

## 数据类

| 现象 | 判断依据 | 处理 |
|---|---|---|
| 通道存在但无数据 | `channel info` 有 `Publishers`、`hz` 为零 | 发布方在等前置数据，查它的上游 |
| 通道无写者 | `channel info` 的 `Publishers` 为空 | 发布进程未建通道或已退出 |
| 数据抖动 | 数值在两个来源间跳变 | 存在两个写者，去掉重复启动 |
| 频率偏低 | `hz` 低于配置的 80% | 回调耗时过长或线程被饿死 |
| 大包传输失败 | 小包正常、点云异常 | `/dev/shm` 不足，或 `AUTOLINK_SHM_MAX_MSG_SIZE` 过小 |

最后一行有两个独立原因，先查容量再查上限：

```bash
df -h /dev/shm | tail -1
echo "AUTOLINK_SHM_MAX_MSG_SIZE=${AUTOLINK_SHM_MAX_MSG_SIZE:-（默认 64 MiB）}"
```

共享内存的默认单条消息上限是 64 MiB；容器里 `/dev/shm` 默认只有 64 MB，两者都与「大点云」冲突，
所以这两个数要一起看。

## 行为类

| 现象 | 判断依据 | 处理 |
|---|---|---|
| 有目标无轨迹 | 任务状态在变、`/plan` 空 | 目标不可达，或 `/global_costmap` 为空 |
| 有轨迹不动 | `/plan` 有输出、`/cmd_vel` 恒零 | 控制器未加载或轨迹已过期 |
| 车辆自行移动 | 无目标却有速度 | 存在第二个指令源（遥操、回放或另一套栈） |
| 位姿跳变 | 位姿通道出现大跳 | 重定位触发，或两处都在发同一段 TF |
| 任务卡住 | 状态长时间不变 | 某个动作未返回，查超时设置 |

第三条最容易被误判为硬件问题。判断方法是看 `/cmd_vel` 的 `Publishers` 数量，多于一个即为多源。

## 资源类

| 现象 | 判断依据 | 处理 |
|---|---|---|
| 启动慢 | 首条日志到就绪的间隔 | 板端正常亚秒级；过慢查磁盘与共享内存 |
| 内存持续增长 | RSS 曲线单调上升 | 查队列积压（录制队列、读者 pending） |
| CPU 打满 | 单核接近 100% | 查是否有回调忙等或采样数过大 |
| 线程数暴涨 | 线程计数持续上升 | 查是否有定时器未停止 |

第二与第四条常同时出现：定时器未停止会持续创建任务，表现为线程与内存一起涨。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[node list] -->|缺项| B[进程类]
  A -->|齐| C[channel info]
  C -->|无 Publishers| D[数据类：发布方]
  C -->|有| E[channel hz]
  E -->|偏低| F[数据类：回调耗时]
  E -->|正常| G[闭环：目标→/plan→/cmd_vel]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B process
  class C,D,E,F,G data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 判据

| 判据 | 阈值 | 出处 |
|---|---|---|
| 频率下限 | 配置的 80% | [运行验证](07_verification.md) |
| 重启上限 | 3 | 系统栈 `autonomy.launch` |
| 共享内存单条消息上限 | 64 MiB | `AUTOLINK_SHM_MAX_MSG_SIZE` |
| `/dev/shm` | 需 ≥ 8 GB（容器） | `--shm-size` |
| 拓扑域号 | 80 | `AUTOLINK_DOMAIN_ID` |

## 使用指南

上报问题前先采集四项，能大幅缩短定位时间：

```bash
autolink node list > /tmp/rep.txt
autolink channel list -v >> /tmp/rep.txt
autolink doctor >> /tmp/rep.txt
df -h /dev/shm >> /tmp/rep.txt
```

再加两样：失败进程的前 50 行日志，以及「启动命令 + 关键环境变量」。这六项足以复现绝大多数运行期
问题。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `nodes=0` 但进程在跑 | 域号或网卡不一致 | 统一 `AUTOLINK_DOMAIN_ID` 与 `AUTOLINK_IP` |
| 通道有人发没人收 | 消费方未订阅 | 查消费方的通道名是否与发布方一致 |
| 点云通道失败 | `/dev/shm` 或消息上限 | 提高 `--shm-size` 与 `AUTOLINK_SHM_MAX_MSG_SIZE` |
| 反复重启后停住 | `respawn_limit=3` 用尽 | 看首条错误，不要调大上限 |
| 位姿来回跳 | 两处都在发 `map → odom` | 只保留定位一处 |
| 任务状态不回写 | `path_revision` 未连或行为树卡住 | 查任务状态日志 |

## 小结

四类现象对应四张表，通用顺序是进程 → 数据 → 频率 → 闭环。`doctor` 的三段输出能一眼区分「进程没
起来」与「起来了但不在同一拓扑」。大包失败要同时看 `/dev/shm` 与 `AUTOLINK_SHM_MAX_MSG_SIZE` 两个数。

## 延伸阅读

- 分层验证判据：[运行验证](07_verification.md)
- 进程依赖与互斥：[多进程栈](03_autonomy_process.md)
- 环境变量全表：[环境变量](04_environment.md)
- 安装期故障：[安装故障排查](../02_Installation/08_troubleshooting.md)

接下来读：[板端资源基线](09_board_task_launch_benchmark.md)。
