# 位姿进度检查器

用位姿变化判断进度：位置或朝向任一变化够大即视为在推进。它继承 `SimpleProgressChecker`，
把朝向门限从 0.35 rad 改成 0.5 rad。两处门限都写死在代码里，没有配置项；而且当前
`ControllerServer` 只构造 `SimpleProgressChecker`，本类没有被接上。

## 数学原理

设基准位姿为 $(x_b,y_b,\theta_b)$，当前位姿为 $(x,y,\theta)$，判据取两者的「与」再整体取反：

$$
\text{stuck}=\underbrace{\sqrt{(x-x_b)^2+(y-y_b)^2}<r}_{\text{位置没动}}
\wedge\underbrace{|\operatorname{wrap}(\theta-\theta_b)|<\alpha}_{\text{朝向没转}}
$$

只要任一项超过门限，就刷新基准并判为「有进度」。$r$ 来自 `required_movement_radius`，$\alpha$ 在
`Initialize` 里写死为 $0.5$ rad；两者都按「与基准的累计差」计算，不是逐拍增量，所以慢速持续运动仍会
积够门限。

| 变化量 | 阈值 | 来源 |
|---|---|---|
| 位置变化 | `required_movement_radius` | 与简单检查器同名字段，配置可覆盖 |
| 朝向变化 | 0.5 rad | `PoseProgressChecker::Initialize` 里赋值，无配置项 |

任一超过阈值即重置基准、判有进度；两者都不满足时，从基准时刻起算，超过
`movement_time_allowance` 才判卡住。它同样是时间窗判据，不是逐拍计数。

```cpp
// autonomy/control/checker/pose_progress_checker.cpp
void PoseProgressChecker::Initialize(const std::string& plugin_name) {
    plugin_name_ = plugin_name;
    SimpleProgressChecker::Initialize(plugin_name);
    required_movement_angle_ = 0.5;
}
```

![三种转速下 20 秒能攒到的航向差](../images/fig_pose_progress.png)

图里三条直线的斜率就是角速度：0.05 rad/s 在 10 秒攒到 0.5 rad，0.02 rad/s 到 20 秒只有 0.40，
0.01 rad/s 只有 0.20。后两条线落在阈值下方，说明它们会在时限到达时被判卡住——这也解释了
为什么「0.5 rad 太大」的直觉通常不成立：它比的是与基准的累计差，只要转得够快，几秒就能过线。

## 与简单检查器的差别

| 项 | 简单检查器 | 位姿检查器 |
|---|---|---|
| 位置门限 | `required_movement_radius` | 同左 |
| 朝向门限 | 0.35 rad（成员默认值） | 0.5 rad（`Initialize` 赋值） |
| 比较方式 | 朝向用 `>=` | 朝向并入 `IsRobotMovedEnough`，用 `>` |
| 能否配置 | 两个 Simple 参数可配，角度不可配 | 只有从父类继承的两个参数可配 |
| 是否接线 | 是，`ControllerServer` 固定构造 | 否，只编译不构造 |

一行行看下来，差别只有「0.5 比 0.35 严」和「比较符是 `>` 不是 `>=`」。把朝向判据并进
`IsRobotMovedEnough` 是结构上的差别，对行为的影响是同一处判定同时服务两个入口，代码少一次
重复计算。

## 谁在用

`ControllerServer::LoadPlugins()` 里写死两行构造：

```cpp
// autonomy/control/controller_server.cpp
auto goal_checker = std::make_shared<checker::SimpleGoalChecker>();
...
auto progress_checker = std::make_shared<checker::SimpleProgressChecker>();
```

注册的 id 只有 `goal_checker` 与 `progress_checker`。`checker_options.*.plugin` 里的字符串会被
读入，却没有参与选类；请求里的 `goal_checker_id` 指向不存在的 id 时也只是回落到默认组合。
所以「把配置改成 PoseProgressChecker」不会生效，本页的实现目前只能当参考代码读。

## 数据流与接口

进度检查器每拍被调用一次，内部保存一个基准位姿；判定通过就刷新基准，不通过则累计时间。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["当前位姿"] --> B["与基准比：位置差 / 朝向差"]
  B --> C{"任一超过门限？"}
  C -->|是| D["刷新基准，返回有进度"]
  C -->|否| E["从基准时刻计时"]
  E --> F{"超过时限？"}
  F -->|是| G["返回卡住"]
  F -->|否| H["继续观察"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D,E,G,H process
  class A data
  class C,F decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 |
|---|---|
| `current_pose` | 当前位姿，带时间戳 |
| 基准位姿 | 上一次判定有进度时保存的位姿 |
| `movement_time_allowance` | 允许原地不动的最长时间 |

| 输出 | 调用方的动作 |
|---|---|
| `true` | 本拍继续控制 |
| `false` | 抛 `FailedToMakeProgress`，任务进入恢复 |

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `required_movement_radius` | double，0.10（配置）/ 0.5（兜底） | 算作移动过的最小位移，米 | 过大会把慢速正常行进判成卡住 |
| `required_movement_angle_` | double，0.5（成员变量，硬编码） | 算作转过了的最小航向差 | 没有配置入口，只能改代码重编 |
| `movement_time_allowance` | double，20（配置）/ 10（兜底） | 允许不动的时长，秒 | 过短在窄道对位时频繁误报 |

前两项在代码里是「配置大于 0 才覆盖」，所以删掉配置块会突然放宽到 0.5 米与 10 秒——症状是
真卡住却很久不报。角度那一项不受配置影响，改配置里的任何字段都不会动它。

## 适用

这些场景适合用「位置或朝向任一变化」的判据，但当前要落地只能改 `SimpleProgressChecker` 的
成员默认值，或者把本类接进 `LoadPlugins()`：

- 需要原地转向的任务（对接、狭小空间调头）
- 转向为主的路径（急弯、掉头）
- 停靠前的精细对位

## 使用指南

本类未接进 `ControllerServer`，当前实际运行的是 `SimpleProgressChecker`。直接使用时注意两个门限
来源不同：位置门限可由参数覆盖，朝向门限在 `Initialize` 里被写成 0.5 rad，没有配置项。

验证方法：让底盘以 0.02 rad/s 原地转，20 秒累计 0.4 rad，小于 0.5，应判卡住；把角速度提到
0.05 rad/s，10 秒即可过线。这个对比能区分「检查器没接线」与「阈值确实没达到」。

直接构造时先给门限再调用：

```cpp
#include "autonomy/control/checker/pose_progress_checker.hpp"

autonomy::control::checker::PoseProgressChecker checker;
checker.Initialize("pose_progress_checker");   // 朝向门限在此写成 0.5 rad
checker.SetRequiredMovementRadius(0.10);
checker.SetMovementTimeAllowance(20.0);

if (!checker.Check(current_pose)) {
  // 20 s 内位移 <= 0.10 m 且转角 <= 0.5 rad：判卡住
}
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 转向中仍被报卡住 | 0.5 rad 在 20 秒内攒不够 | 提高角速度，或改小 `required_movement_angle_` 后重编 |
| 微小摆动被判有进度 | 门限相对控制噪声太小 | 增大角度或位置门限 |
| 改配置无反应 | 本类没有被构造 | 见「谁在用」；配置只对两个 Simple 参数生效 |
| 与目标检查器冲突 | 容差设置不一致 | 统一两处容差 |

## 与目标检查器的配合

两者阈值需要互补，否则会在末端互相打架：

| 目标容差 | 进度阈值 | 结果 |
|---|---|---|
| 宽松 | 宽松 | 稳定但粗糙 |
| 宽松 | 严格 | 末端被判卡住 |
| 严格 | 宽松 | 稳定但精度依赖控制器 |
| 严格 | 严格 | 易卡在最后几厘米 |

推荐组合是「目标严格、进度宽松」：到达判据求精，过程判据留给控制器足够余量。

## 小结

位姿进度检查器把「进度」从位移扩展到姿态，门限 0.5 rad 比简单版更严。它当前只编译不接线：
改配置换不到它，改它的角度也只能改代码。读这一页的价值在于看清两套判据的差异，以及
「配置字段存在」与「配置生效」是两件事。

## 延伸阅读

- 位移判据：[简单进度检查器](04_simple_progress_checker.md)
- 到点判据：[简单目标检查器](01_simple_goal_checker.md)
- 检查器总览：[检查器](../02_checkers.md)
