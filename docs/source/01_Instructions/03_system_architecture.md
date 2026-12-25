# 架构与能力

**一条「去 B 点」的指令进入系统后，经过哪些进程、哪些通道、哪些坐标变换，才变成底盘上的轮速。**
这是本章的主线；后面所有章节都能挂到链路的某一环上。

## 问题与适用场景

排障时最常见的困境是「进程都在、日志也干净，但车不动」。这时需要能沿着链路往下走：目标进了没有、
路径算出来没有、速度发出去了没有。本页的分层与七步流程就是这张地图。

| 你遇到的问题 | 对应环节 |
|---|---|
| 目标发出去没反应 | 第 1–2 步（下发与拆解） |
| 有目标但没有路径 | 第 3–4 步（可达性校验与全局规划） |
| 有路径但速度为零 | 第 5–6 步（局部规划与跟随） |
| 有速度但车不动 | 第 7 步（执行层与底盘） |
| 行为反直觉（贴墙、绕远） | 决策层的代价与约束配置 |

## 四层

| 层 | 包含 | 对外接口 | 更换的代价 |
|---|---|---|---|
| 应用层 | `task`（任务状态机与行为树）、navigator 编排 | gRPC 命令、任务状态通道 | 换流程只改树 |
| 决策层 | `planning`（全局与局部规划）、`control`（路径跟随） | `Plan`、轨迹、`/cmd_vel` | 换算法只换插件 |
| 感知与状态层 | `localization`（位姿）、`map`（代价地图）、`perception`（障碍） | `map → odom`、代价地图、检测 | 换后端改配置 |
| 硬件层 | `autodriver`（底盘/雷达/相机）、`autosim`（同构仿真） | `/cmd_vel`、`/odom`、传感器通道 | 换硬件改驱动 |

**层间不直接调用。** 决策层不 `#include` 定位域的私有头文件，只读通道里的位姿与变换树。这条约束换来
两个能力：单域替换（换 SLAM 不动规划）、单域回放（录一条通道就能复现问题）。

## 一次导航的七步

![一次导航的七个步骤：目标从 gRPC 进，速度从 control 出，第 6 步锁在 20 Hz](images/fig_nav_datapath.png)

| 步 | 动作 | 产出 |
|---|---|---|
| 1 | 下发：gRPC 或任务通道写入目标 | `/goal_pose`（`PoseStamped`） |
| 2 | 拆解：`task` 把目标转成一次导航请求，交给行为树编排 | 一次导航请求 |
| 3 | 补全：`planning` 读当前位姿与全局代价地图，校验可达性 | 可达性结论 |
| 4 | 全局：按请求或默认规划器生成路径（任务层默认 `far_planner`） | `/plan`（`nav_msgs/Path`） |
| 5 | 局部：控制器按控制周期生成候选或求解 | 带时戳的轨迹 |
| 6 | 跟随：`control` 以 `controller_frequency: 20` 输出 | `/cmd_vel` |
| 7 | 执行：`autodriver` 或 `autosim` 消费速度并回写 | 轮速与里程计 |

第 6 步与频率强绑定：`controller_frequency: 20`（即 50 ms 一拍）必须与 MPPI 的 `model_dt: 0.05`
一致，否则预测轨迹与真实执行错位，表现为系统性超调或滞后。

这七步对应的名字都是代码里的常量，排查时直接拿去搜：`/goal_pose`、`/compute_path_to_pose`（action）、`/plan`、`/follow_path`（action）、`/cmd_vel`。

第 4 步的「默认规划器」有两层，容易读成一个值：

| 层 | 配置 | 值 | 什么时候生效 |
|---|---|---|---|
| 探索与任务层 | `task/conf/navigator.pb.txt` | `far_planner` | 任务层发起导航时覆盖编译期默认 |
| 规划服务本身 | `planning/conf/planner.pb.txt`、`system/conf/autonomy.pb.txt` | `navfn_planner` | 请求里没写规划器 id 时 |

也就是说：从任务层发起的一次导航走 FAR；直接向 `PlannerServer` 发一个不带 id 的请求走 NavFn。两者都在 `planner_plugins` 里注册过，所以都能跑通，差别只在「谁选的」。代码里的覆盖在`navigation.cpp`：`navigator.default_planner_id()` 非空才覆盖编译期的 `navfn_planner`。

## 进程拓扑

默认部署把每个域拉成一个进程，进程名即 `autonomy.<domain>`：

| 进程 | 主要职责 | 关键输出 |
|---|---|---|
| `autonomy.monitor` | 健康检查、看门狗 | 健康快照、`HazardLevel` |
| `autoloop.recorder` | 证据录制 | `.record` 文件 |
| `autonomy.localization` | SLAM 与位姿 | `map → odom`、地图、轨迹 |
| `audio` | 语音唤醒与播报 | 音频事件 |
| `perception`（DAG 组件） | 检测、分割、障碍 | 检测结果、障碍点云 |
| `autonomy.control` | 轨迹跟随 | `/cmd_vel` |
| `autonomy.planning` | 全局与局部规划 | `/plan`、`/global_costmap` |
| `autonomy.task` | 任务状态机与行为树 | 任务状态、目标 |
| `autonomy.bridge` | 对外 gRPC | `:5005` 上的 RPC |

三处需要说清：**`map` 没有独立进程**，它作为库被规划与控制加载（代价地图在各自进程内实例化）；**perception 以 DAG 组件运行**，由 mainboard 加载 `perception.dag`，而非独立二进制；
**`prediction` 只有接口**，流水线与预测量化尚未实现，实际只有 `common/motion_model` 的三种运动模型
可用。

进程间只有通道，没有共享全局状态。好处是故障隔离：控制进程崩溃不会带走定位；代价是每个进程都要
有自己的配置与日志上下文。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[/goal_pose/] --> B[task 行为树]
  B -->|action| C[/compute_path_to_pose/]
  C --> D[planning]
  D -->|/plan| E[/follow_path/]
  E --> F[control]
  F -->|/cmd_vel| G[autodriver 或 autosim]
  G -.->|/odom| F
  H[localization] -.->|map→odom| D
  I[perception] -.->|障碍| D

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D,F,H,I process
  class A,C,E data
  class G external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `controller_frequency` | double，20 Hz（`controller.pb.txt`） | 决策层的控制周期 | 必须与 `model_dt` 匹配；不一致时控制与预测各跑各的节拍 |
| `model_dt` | double，0.05 s | 预测步长 | 与 `controller_frequency` 的倒数不符时，预测轨迹的时间轴失真 |
| `default_planner_id` | string；任务层 `far_planner`，规划服务 `navfn_planner` | 全局规划器 | 两层各有一个值，改一处不会同步另一处 |
| `goal_reached_tolerance` | double，0.20 m（不生效） | 应用层的到点判定 | 真正生效的是控制器 `xy_goal_tolerance`，改 navigator 无效 |
| `bt_loop_duration` | int，10 ms（不生效） | 行为树 tick 周期 | 周期由 `BtDefaults` 按树写死 |

## 使用指南

沿链路验证，四步走到底：

```bash
autolink channel hz /goal_pose     # 1–2 目标是否进入
# 发一个目标后：
autolink channel hz /plan          # 3–4 路径是否产出
autolink channel echo /cmd_vel     # 5–6 速度是否输出
autolink channel hz /odom          # 7 执行层是否回写
```

某一步为零就停在那一步查，不要跳着看。

## 失败模式

| 现象 | 环节 | 处理 |
|---|---|---|
| 目标通道无数据 | 1 | 检查下发方与任务层订阅 |
| 有目标无 `/plan` | 3–4 | 查 `/global_costmap` 是否为空 |
| 有 `/plan` 无 `/cmd_vel` | 5–6 | 查控制器插件与到达判定 |
| 有 `/cmd_vel` 无 `/odom` | 7 | 查驱动或仿真后端 |
| 车动但轨迹贴墙 | 决策层 | 查代价地图膨胀参数 |

## 小结

四层之间只有通道与变换树两种接口，因此单域可替换、单域可回放。一条导航经过七个步骤，第 6 步与
20 Hz 控制频率强绑定。`map` 是被加载的库而非进程，`prediction` 目前只有接口与运动模型。

## 延伸阅读

- 定位如何产出位姿：[定位架构](../06_Localization/05_architecture.md)
- 规划器与控制器的调用契约：[规划算法总览](../08_Planning/02_planner_algorithms.md)
- 行为树的编排细节：[单点导航树](../16_Navigator/04_navigate_to_pose.md)
- 仓库目录与构建目标：[仓库与生态](04_repository.md)
