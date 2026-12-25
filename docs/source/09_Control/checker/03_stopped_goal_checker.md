# 停止目标检查器

在位置判据之外要求车辆已停稳：线速度与角速度都低于阈值。它防的是「冲过目标」与「到点
后仍在滑行」。

## 数学原理

四个条件取逻辑与，任何一项不成立都继续任务：

$$
\text{stopped}= \bigl(\lVert p-p_g\rVert<r_{xy}\bigr)\wedge
\bigl(|\Delta\psi|\le r_\psi\bigr)\wedge
\bigl(\lVert v_{xy}\rVert<v_{\text{stop}}\bigr)\wedge
\bigl(|\omega_z|<\omega_{\text{stop}}\bigr)
$$

速度项的作用是把「经过」与「停住」分开：位置在容差内只说明到过，速度低于阈值才说明停得下来。

| 条件 | 阈值 | 说明 |
|---|---|---|
| 位置与朝向 | `xy_goal_tolerance` 与 `yaw_goal_tolerance` | 复用 `SimpleGoalChecker::IsGoalReached` |
| 平移速度 | `trans_stopped_velocity`，0.25 m/s | 取线速度模长 |
| 角速度 | `rot_stopped_velocity`，0.25 rad/s | 取 z 轴分量绝对值 |

三者同时满足才判成功。任何一项不满足，任务继续。

两个速度阈值的缺省值都是 0.25（米每秒 / 弧度每秒），且**目前不从配置读**——源码里那两行读参数
被注释掉了。要改只能改代码或派生一个类。

和 `PositionGoalChecker`、`PoseProgressChecker` 一样，本类也没有被 `ControllerServer::LoadPlugins()`
构造——那里只 `make_shared` 了 `SimpleGoalChecker` 与 `SimpleProgressChecker`。要用它得自己接线。

## 为什么需要速度判据

只判位置时，高速通过目标点的瞬间就会满足距离条件，任务被提前判为成功，但车还在向前
冲。速度判据把「停住」纳入定义。

![四个条件串行成立才报成功，速度低于 0.25 才算停稳](../images/fig_stopped_gate.png)

上半部分四道门是「与」的关系：位置、朝向、线速度、角速度都满足才上报成功。下半部分是一次典型
到点：3.2 秒时位置已经进入容差，但速度还有 0.45 m/s，此时不判成功；速度降到 0.25 以下之后才
算停稳。这一小段就是「车已经到点却还在往前滑」被拦下来的地方。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["位姿 + 目标 + 实测速度"] --> B["SimpleGoalChecker：位置与朝向判定"]
  B --> C["线速度模长 + 角速度绝对值"]
  C --> D{"四项同时为真？"}
  D -->|是| E["true"]
  D -->|否| F["false"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B entry
  class C,E,F process
  class A data
  class D decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 用在哪一项 |
|---|---|
| 位置与朝向 | 前两项，复用父类终止入口 |
| 线速度 `vx, vy` | 第三项，取模长 |
| 角速度 `wz` | 第四项，取绝对值 |

输出仍是布尔值。与父类的差别只在「成功」被推迟到速度降下来之后。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `xy_goal_tolerance` | double，配置 0.10 / 代码兜底 0.25 | 位置容差 | 调大停得远，调小反复微调 |
| `trans_stopped_velocity` | double，0.25 硬编码 | 判定「已停住」的线速度阈值 | 大于噪声就判不出静止；读参数的代码被注释，改配置无效 |
| `rot_stopped_velocity` | double，0.25 硬编码 | 判定「已停住」的角速度阈值 | 同上；要改只能改代码重编 |

第二项是主要风险：阈值设得比噪声大，车在轻微蠕动时也会被判为「已停」。

## 适用

| 场景 | 结论 |
|---|---|
| 充电桩对接 | 适用 |
| 上下料 | 适用 |
| 巡检点拍照 | 适用 |
| 高速通过点 | 不适用（本就要通过） |

## 使用指南

本类未接线，不能靠配置启用。要在工程里用它，需在构造控制器的位置显式创建，并把两个速度阈值
写成自己的常量或派生类的成员——源码里读参数的两行是注释状态，改 YAML 不会生效。

验证时给一个「位置已到、速度仍为 0.4 m/s」的状态，应返回 `false`；速度降到 0.2 m/s 后再调，才
返回 `true`。若两次都返回 `true`，检查是否误用了父类的 `IsGoalReached`。

未接线，直接构造使用：

```cpp
#include "autonomy/control/checker/stopped_goal_checker.hpp"

autonomy::control::checker::StoppedGoalChecker checker;
checker.SetTolerances(0.10, 0.15);   // 位置与朝向容差

const bool done = checker.IsGoalReached(pose, goal, velocity);
// 位置已到、v=0.4 m/s：false；降到 0.2 m/s 才返回 true
```

两个速度阈值固定为 0.25：`rot_stopped_velocity_` 与 `trans_stopped_velocity_`，没有 setter。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 到点后长时间不结束 | 速度阈值过小，噪声永不满足 | 适当放宽 |
| 未停稳就成功 | 阈值过大 | 收紧阈值 |
| 抖动导致反复成功/失败 | 阈值接近噪声水平 | 加滤波或加大阈值 |

## 数值示例

以 0.5 米每秒巡航、减速度上限 2.5 为例：

| 量 | 值 | 说明 |
|---|---|---|
| 制动距离 | 0.05 米 | 由速度与减速度算出 |
| 位置容差 | 0.04 米 | 应大于制动距离的量级 |
| 停稳判定 | 约 0.2 秒 | 速度衰减到阈值以下 |

位置容差小于制动距离时，车辆会在减速过程中反复越界，表现为在目标附近来回挪动。

## 小结

停止目标检查器用三个条件定义「到达且停稳」。速度阈值要在噪声与严谨之间取平衡。

## 延伸阅读

- 位置判据：[位置目标检查器](02_position_goal_checker.md)
- 过程监控：[简单进度检查器](04_simple_progress_checker.md)
- 检查器总览：[检查器](../02_checkers.md)
