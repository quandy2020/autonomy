# 板端资源基线

RK3588 上只启动导航三进程（规划、控制、任务）时，实测 CPU、内存与线程占用如下，用于容量规划
与自身回归对比，不作跨系统排名。

## 问题与适用场景

板端最常被问的两个问题是「这块板跑得动吗」和「改完之后是不是变重了」。前者要看空闲与启动两档
占用，后者要有同口径的基线。两者都要求工况写清楚——空闲、带目标、开感知是三种完全不同的负载，数字
不可互换。

| 场景 | 该看哪组数 | 说明 |
|---|---|---|
| 选型：能不能跑 | 空闲 CPU 与 RSS | 决定常驻成本 |
| 选型：启动是否够快 | 启动 CPU 与就绪时间 | 决定上电到可用的等待 |
| 回归：改动是否变重 | 同工况重测后对比 | 见下文「回归使用」 |
| 容量：还能加多少负载 | 剩余 CPU、内存余量 | 空闲占用是下限，不是上限 |

## 数据来源与边界

这组数字来自一次在 RK3588 板卡上的实测记录，**不是仓库里的产物文件**，因此无法用脚本直接复现；
复现需要在同型号板卡上按后文步骤重测。引用前请核对四个条件：

| 条件 | 本组取值 |
|---|---|
| 平台 | RK3588，8 核 |
| 内存 | 7.7 GiB，无交换分区 |
| 负载 | 仅 `task.launch`：规划 + 控制 + 任务 |
| 状态 | 空闲稳态，无目标下发，感知未参与 |

「空闲稳态」指进程已就绪、没有导航目标、定位不参与。带目标或开感知会明显不同，不能与本组比较。

## 总览

![板端三进程基线的实测占用，用来判断这块板子够不够用](images/fig_board_baseline.png)

| 指标 | 数值 |
|---|---|
| 稳态 CPU（合计） | 单核的 7% 到 8%（八核合计约 1%） |
| 启动 CPU（约 6 秒） | 单核的 28% |
| RSS 合计 | 360 到 370 MiB |
| PSS 合计 | 估计约 120 MiB |
| 线程合计 | 110 以上 |
| 拉起到就绪 | 亚秒级；共享内存就绪约 600 毫秒 |

CPU 的两种口径要分清：「单核百分比」是 `top` 默认按单核归一的读数，「八核合计」才是整机占用。
7% 到 8% 的单核读数对应整机约 1%，这是常被高估的一处。

## 分进程

| 进程 | 启动 CPU | 空闲 CPU | RSS | 线程 |
|---|---|---|---|---|
| `autonomy.task` | 约 9.8% | 约 2.2% 到 2.4% | 124 到 128 MiB | 45 |
| `autonomy.control` | 约 9.3% | 约 2.5% | 114 到 117 MiB | 33 |
| `autonomy.planning` | 约 9.0% | 约 2.5% 到 2.8% | 111 到 113 MiB | 32 |
| `autolink launch` | 可忽略 | 可忽略 | 10 到 11 MiB | 1 |

三个业务进程的空闲占用接近（2.2% 到 2.8%），说明空闲开销主要来自通信与定时器，而不是算法——
三个域的算法在空闲时几乎都不跑。这条推论是后面「回归使用」的判据基础。

## 启动时序

| 时刻 | 事件 |
|---|---|
| 0 毫秒 | 解析启动文件 |
| 约 80、120、160 毫秒 | 规划、控制、任务依次就绪 |
| 约 600 毫秒 | 共享内存发现完成 |

三条业务进程的就绪间隔约 40 毫秒，说明启动顺序上的等待很短；600 毫秒的共享内存就绪才是「启动到
可收发数据」的真实门槛。**进程就绪 ≠ 通道可用**，这是本页最实用的一条结论。

## 与文献数据的对照

| 维度 | Nav2 多进程 | Nav2 组合 | 本栈空闲 |
|---|---|---|---|
| CPU（单核百分比） | 154.3 | 110.5 | 7 到 8 |
| PSS（MiB） | 116.6 | 77.8 | 估计约 118 |
| 进程数 | 15 | 单容器 | 3 |
| 拉起方式 | 生命周期管理，秒级 | 同左 | 亚秒 |

Nav2 两组数据来自公开文献的 Table I（树莓派 4、Gazebo 稳态导航）。这张表只能用来看「量级差」，不能
当作严格 A/B，因为四个维度都不同：

| 差异 | 文献 | 本组 |
|---|---|---|
| 平台 | 树莓派 4 | RK3588 |
| 工况 | 稳态导航 | 空闲 |
| 算法 | Nav2 默认规划器与控制器 | 本栈配置 |
| 口径 | PSS | RSS 为主，PSS 为估计 |

## 怎么复现

在同一块板卡上，用 CMake 布局启动导航三进程：

```bash
export PATH="$PWD/build/board/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/task/launch"
autolink launch start task.launch
```

两种构建的命令相同，最后一行就是 `autolink launch start task.launch`。

另开终端采样，三次取中位：

```bash
top -H -b -n1 -p "$(pgrep -f autonomy.planning)" | tail -5
ps -o rss,nlwp,pcpu -p "$(pgrep -f autonomy.task)" \
   -p "$(pgrep -f autonomy.control)" -p "$(pgrep -f autonomy.planning)"
df -h /dev/shm | tail -1
```

采样时记录三件事：是否空闲、是否有目标下发、感知是否启动。缺任一条，数字都不能与本页比较。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A[task.launch] --> B[planning]
  A --> C[control]
  A --> D[task]
  B --> E[共享内存段]
  C --> E
  D --> E
  E -->|约 600 ms| F[可收发数据]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,D process
  class F data
  class E failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 规模

| 项 | 本组取值 | 说明 |
|---|---|---|
| 进程数 | 3 + 监督进程 | 只有导航链 |
| 线程/进程 | 32–45 | 与域内线程池规模相关 |
| RSS/进程 | 111–128 MiB | 含共享内存映射 |
| 空闲 CPU/进程 | 2.2%–2.8% | 单核口径 |

## 回归使用

把本页数值当基线，改动后在同一工况重测：

| 变化 | 预期方向 | 判断 |
|---|---|---|
| 新增定时器 | 空闲 CPU 上升、线程增加 | 正常，但要看幅度 |
| 更换规划器 | 启动 CPU 变化、空闲基本不变 | 空闲 CPU 翻倍说明有循环在跑 |
| 开启感知 | 空闲 CPU 与内存显著上升 | 属预期，需另建基线 |
| 打开录制 | RSS 上升、CPU 小幅上升 | 队列积压时 RSS 会持续涨 |

若空闲 CPU 翻倍或线程数暴涨，优先查「定时器未停止」与「多源重复发布」，而不是怀疑算法变慢——
空闲时算法几乎不执行。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| CPU 读数远超本页 | 用了整机口径 vs 单核口径 | 统一口径再比 |
| RSS 远大于本页 | 开了感知或录制 | 关掉后重测 |
| 内存持续上涨 | 队列积压（录制/读者） | 查队列深度与消费速率 |
| 线程数比本页多一倍 | 域被启动两次 | 查 `node list` 是否重复 |
| 启动慢于亚秒级 | 磁盘或 `/dev/shm` 慢 | 查挂载与容量 |
| 采样三次差异大 | 有后台任务 | 确认真正空闲后重测 |
