# 运行概览

一套完整系统是九个进程、三条数据链和四个观测点：进程各管一段，三条链在规划处汇合，四个观测点
用来确认它真的在工作。后面所有运行问题都以这张图为基准。

## 问题与适用场景

排障时最常见的失误是「不知道自己在看哪条链」。看到一个空通道，先要能说出它属于位姿链、障碍链还是
任务链——这决定了该去看定位、感知还是任务。本页就是给这件事提供一张对照图。

| 你在看 | 属于哪条链 | 上游是 |
|---|---|---|
| `/plan` 空 | 位姿链 + 障碍链的交点 | 定位 + 代价地图 |
| `/cmd_vel` 零速 | 控制环 | `/plan` |
| 目标被拒 | 任务链 | 定位就绪、地图可用 |
| 障碍通道空 | 障碍链 | 感知进程与相机/激光 |

## 九个进程

系统级启动文件按层次排列九个 `<module>`：

| 顺序 | 进程 | 职责 | 关键输出 |
|---|---|---|---|
| 1 | `autonomy.monitor` | 健康检查与看门狗 | 健康快照、`HazardLevel` |
| 2 | `autoloop.recorder` | 证据录制 | `.record` 文件 |
| 3 | `autonomy.localization` | SLAM 与位姿 | `map → odom`、地图、轨迹 |
| 4 | `audio` | 语音唤醒与播报 | 音频事件 |
| 5 | `autonomy.perception` | 检测、分割、障碍 | 检测结果、障碍点云 |
| 6 | `autonomy.control` | 轨迹跟随 | `/cmd_vel` |
| 7 | `autonomy.planning` | 全局与局部规划 | `/plan`、`/global_costmap` |
| 8 | `autonomy.task` | 任务编排与行为树 | 任务状态、目标 |
| 9 | `autonomy.bridge` | 对外接口 | gRPC `:5005` |

顺序不是任意排列：监控先起是为了在它保护下启动其余进程；定位先于规划因为规划需要位姿。控制排在
规划之前不影响正确性——控制先起时只是没有轨迹可跟，会一直输出零速。

## 三条主链

![三条主链在规划处汇合](images/fig_three_chains.png)

| 链 | 路径 | 断了会怎样 |
|---|---|---|
| 位姿链 | localization → 位姿/地图 → planning → control | 有目标但无轨迹 |
| 障碍链 | perception → 代价地图 → planning | 路径穿过障碍（膨胀层缺数据） |
| 任务链 | task → 目标 → planning → 状态回写 | 目标到不了规划，或状态不回写 |

三条链在**规划**处汇合，所以规划是所有问题的交点：位姿链断、障碍链断、任务链断，最终都表现为
「`/plan` 没有输出」或「`/plan` 不对」。这就是为什么排障总要先看 `/plan`。

## 每个模块的四个属性

启动文件里每个 `<module>` 声明四个属性，它们直接决定运行期行为：

| 属性 | 取值 | 作用 |
|---|---|---|
| 装载方式 | `type=binary` 或 `<dag_conf>` | 可执行进程，或进程内的节点图 |
| `process_name` | 命令行字符串 | 可执行名加参数 |
| `exception_handler` | `respawn` 或 `exit` | 崩溃后是否重启 |
| `respawn_limit` | 整数（系统栈统一为 3） | 连续重启次数上限 |

第三、四项是有意义的保护：配置错误时进程会立即崩溃，若无限重启会形成日志风暴并掩盖根因；停在
上限状态反而更容易定位。唯一用 `exit` 的是 `sim_fullstack.launch` 里的 `autosim`——它是 L0 数据源，
重启后状态与上层不同步。

## 两种装载方式

| 方式 | 声明 | 例子 | 通信 |
|---|---|---|---|
| 二进制 | `<type>binary</type>` + `process_name` | planning、control | 跨进程通道 |
| 节点图 | `<dag_conf>` 指向 DAG 文件 | audio | 图内节点直接互联 |

图模式把多个小节点放进一个进程，省去跨进程开销；二进制作业让单个域可以独立重启、独立限资源。
选择依据是「这个域需不需要单独重启」。

## 四个观测点

| 观测点 | 命令 | 看什么 |
|---|---|---|
| 进程 | `autolink node list` | 哪些进程已加入拓扑 |
| 通道 | `autolink channel list -v` / `channel info <ch>` | 有哪些流、谁在发谁在收 |
| 频率 | `autolink channel hz <ch>` | 是否按时到达 |
| 自检 | `autolink doctor` | 环境变量、通道数、节点数 |

四个观测点按依赖顺序用：进程在、通道有、频率对、拓扑一致。`doctor` 的输出是三段：`Environment`
（`AUTOLINK_DOMAIN_ID`、`AUTOLINK_IP`）、`Topology`（`channels=` / `nodes=` 计数）、`Summary`（含一条
提示：用共享内存时 `AUTOLINK_IP` 应当是真实网卡地址）。

## 最小与完整部署

| 部署 | 包含 | 适合 |
|---|---|---|
| 最小 | 定位 + 规划 + 控制 + 任务 | 单机导航验证 |
| 完整 | 增加监控、感知、音频、桥接、录制 | 交付与联调 |
| 仿真 | 完整 + 仿真后端 | 无硬件验证 |

最小部署省掉的是可观测性与对外接口，不影响导航本身。交付时再加回，便于区分「算法问题」与
「集成问题」。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  L[localization] -->|位姿 / map| P[planning]
  C[perception] -->|障碍 / 代价| P
  T[task] -->|目标| P
  P -->|/plan| K[control]
  K -->|/cmd_vel| D[驱动或仿真]
  P -.->|状态| T

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class L,P,C,T,K process
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 规模

| 项 | 系统栈取值 | 说明 |
|---|---|---|
| 进程数 | 9 | 见进程表 |
| `exception_handler` | `respawn` | 仿真后端例外为 `exit` |
| `respawn_limit` | 3 | 同一模块统一 |
| 启动到就绪 | 亚秒级（板端实测） | 见[板端资源基线](09_board_task_launch_benchmark.md) |

## 使用指南

先看拓扑，再看链：

```bash
autolink node list
autolink doctor
autolink channel info /plan
autolink channel hz /plan
```

`/plan` 有条目但没频率，说明规划被请求过却失败；完全没有条目，说明没有任何规划请求到达——这两种
情况的排查方向完全不同。

## 失败模式

| 现象 | 属于 | 处理 |
|---|---|---|
| 九个进程只出现七个 | 进程层 | 看缺的两个域的启动日志 |
| 同名节点两个 | 进程层 | 停了重复的启动文件 |
| `/plan` 无条目 | 任务链 | 检查 `/goal_pose` 是否被任务层订阅 |
| `/plan` 有条目无频率 | 位姿链或障碍链 | 查 `/global_costmap` 与定位 |
| `/cmd_vel` 零速 | 控制环 | 查控制器插件与路径有效期 |

## 小结

九个进程按「监控 → 定位/感知 → 控制/规划/任务 → 桥接」排列，每个模块四个属性决定行为。三条链
（位姿、障碍、任务）在规划处汇合，因此 `/plan` 是排障的第一观察点。四个观测点按进程、通道、频率、
自检的顺序使用。

## 延伸阅读

- 启动文件与互斥：[多进程栈](03_autonomy_process.md)
- 分层验证判据：[运行验证](07_verification.md)
- 各域内部结构：[定位架构](../06_Localization/05_architecture.md)、[控制架构](../09_Control/01_architecture.md)
- 任务编排：[单点导航树](../16_Navigator/04_navigate_to_pose.md)

接下来读：[快速运行](02_quickstart.md)。
