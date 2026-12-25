# 速度平滑器

控制器输出的是「这一拍想要的速度」，底盘需要的是「来得及执行的速度」。两者之间差的是加速度
与转向变化率的限制。`autonomy/control/utils/velocity_smoother.*` 提供这层限制。

先说明当前状态：该实现已随 `autonomy_control` 编译，但控制链路没有调用它。`controller_server`
把控制器的输出交给原生通道准入后直接写出，中间没有平滑环节。本页讲算法与选型，实现细节、
构造期校验与接入步骤见[平滑器实现](smoother/01_velocity_smoother_impl.md)。

## 问题与适用场景

控制器的每拍输出是独立的，两拍之间可能出现 0.5 m/s 的跳变。轮式底盘无法在 50 ms 内完成这种
跳变，结果是打滑、里程计失真、电机大电流。平滑把阶跃变成斜坡，斜率由加速度上限决定。

| 场景 | 结论 | 理由 |
|---|---|---|
| 大型底盘、重载 | 必需 | 惯性大，阶跃会打滑 |
| 载人平台 | 必需 | 加速度阶跃直接变成体感 |
| 小型差速底盘（TurtleBot 级） | 可选 | 驱动器本身常有斜坡 |
| 需要厘米级对位 | 谨慎 | 死区会吞掉微小指令 |
| 遥操 | 建议 | 人手输出本身就是阶跃 |

## 数学原理

平滑的核心是给每个轴的本拍增量加一个上下界，界由加速度上限与平滑频率决定。设当前值 $v_c$、
指令值 $v_d$、加速上限 $a$、减速上限 $d$（负数）、平滑频率 $f$：

$$
\Delta_{\max}=\begin{cases} a/f & |v_d| \ge |v_c| \ \text{且}\ v_c v_d \ge 0 \\ -d/f & \text{其他} \end{cases}
\qquad
\Delta_{\min}=-\Delta_{\max}
$$

分支判据是「绝对值在变大、且两者同号」，不是简单的 $v_d \ge v_c$。换向时 $v_c v_d < 0$，走的是
减速分支——从 $+0.3$ 退到 $-0.1$，用刹车斜率而不是加速斜率。

每拍输出：

$$
v_k = v_{k-1} + \mathrm{clamp}\big(\eta\,(v_d - v_{k-1}),\ \Delta_{\min},\ \Delta_{\max}\big)
$$

$\eta$ 只在 `scale_velocities` 打开时生效，缺省为 1。打开时每个轴先算一个「按本轴限幅刚好不超」
的比例 $\eta_i = \Delta_{\max,i}/(v_{d,i}-v_{c,i})$，取值落在 $(0,1)$，然后取**最小**的那个
（最保守的一轴说了算），三轴统一乘上。

这里与常见写法有两个差别：$\eta$ 不会大于 1，也不是取最大值。取最小是让最吃紧的那一轴决定整体节奏，
其余轴跟着慢下来，转弯时线速度会主动让步。

:::{note}
**缺省不是统一缩放。** `scale_velocities` 缺省为 false，此时 $\eta=1$，三个轴各自夹到自己的增量界。
逐轴独立限幅会让加速过程中曲率发生变化——想保持曲率，要显式打开 `scale_velocities`。
:::

![阶跃与斜坡（算法示意，未接入链路）](images/fig_velocity_smoother.png)

虚线是控制器指令，实线是按上述公式算出的输出，$a=1.0$、$f=20$。图里那段 0.04 m/s 的小台阶
被死区吞掉，输出保持为零：死区抑制电机嗡鸣，代价是失去厘米级微调能力。死区必须小于
「最小有效对位速度」。

## 数据流与接口

![平滑器的算法四步与接线现状](images/fig_smoother_chain.png)

实线是类内部真实发生的计算，虚线是仓库里**尚未存在**的接线。类里没有节点、没有订阅、没有发布，
`inputCommandCallback`、`inputCommandStampedCallback`、`smootherTimer` 三个入口都是 `protected`
且从未绑定。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A[/cmd_vel 原始指令/] -.未接线.-> B[VelocitySmoother]
  C[里程计 /odom] -.未接线.-> B
  B -.无 writer.-> D[/cmd_vel 平滑后/]
  E[controller_server] --> F[原生通道准入] --> G[/cmd_vel 实际输出/]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,E process
  class A,C,D,F,G data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方法 | 作用 | 可见性 |
|---|---|---|
| `findEtaConstraint` | 按当前值、指令值与加速度上限算 $\eta_i$，无需缩放时返回 -1 | public |
| `applyConstraints` | 用 $\eta$ 算出本拍输出 | public |
| `inputCommandCallback` | 接收 `Twist` | protected，未绑定 |
| `inputCommandStampedCallback` | 接收 `TwistStamped` | protected，未绑定 |
| `smootherTimer` | 按 `smoothing_frequency` 推进一拍 | protected，未绑定 |

| 输入 | 说明 |
|---|---|
| `Twist` / `TwistStamped` | 原始速度指令 |
| `nav_msgs/Odometry` | 闭环模式下用于取当前速度 |
| `velocity_timeout` | 超过该时间没有新指令则改发零速 |

## 参数

参数定义在 `control/proto/smoother_options.proto`，数值缺省在构造函数里兜底。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `smoothing_frequency` | double，20.0 | 步长分母，Hz | 与控制器频率不一致时实际加速度与设定不符 |
| `feedback` | string，`OPEN_LOOP` | 当前值取指令还是取实测 | 写错字符串会在构造时报错并返回 |
| `scale_velocities` | bool，false | 三轴共用最保守的 $\eta$ | 缺省 false 时逐轴独立限幅，曲率会变 |
| `max_velocity` | double[3]，{0.50, 0.0, 2.5} | 指令上限 | 低于底盘能力会限制巡航速度 |
| `min_velocity` | double[3]，{-0.50, 0.0, -2.5} | 下限 | 填正数会在构造时报错 |
| `max_accel` | double[3]，{2.5, 0.0, 3.2} | 加速斜率 | 大于实际能力时仍会打滑 |
| `max_decel` | double[3]，{-2.5, 0.0, -3.2} | 减速斜率，必须为负 | 填正数会在构造时报错，而不是减速方向算反 |
| `deadband_velocity` | double[3]，{0.0, 0.0, 0.0} | 死区，只作用于输出 | 过大会吞掉对位指令 |
| `velocity_timeout` | double，1.0 | 指令超时，秒 | 过大时上游断了还在动 |
| `odom_topic` | string，`odom` | 闭环订阅的里程计 | 名称不符时闭环拿不到实测 |
| `odom_duration` | double，0.1 | 实测速度的滑动平均窗口，秒 | 过大会把加速过程抹平 |
| `use_realtime_priority` | bool，false | 声明用实时优先级 | 本类没有读取点，改了不改变行为 |

第三维是角速度；第二维（横向）对差速底盘恒为 0，全向底盘才使用。

## 使用指南

算法层可以直接调，不需要节点：

```cpp
using autonomy::control::proto::VelocitySmootherOptions;
using autonomy::control::utils::VelocitySmoother;

VelocitySmootherOptions options;      // 按 conf 填 max_accel 等
VelocitySmoother smoother(options);

double eta = smoother.findEtaConstraint(v_curr, v_cmd, max_accel, max_decel);
double v_out = smoother.applyConstraints(v_curr, v_cmd, max_accel, max_decel, eta);
```

`findEtaConstraint` 返回 -1 表示本拍不需要缩放，此时 `applyConstraints` 仍可传 1.0。

要接进运行栈，还得补输入订阅、定时器与输出 writer 三处，见
[平滑器实现](smoother/01_velocity_smoother_impl.md)的「使用指南」。接入点在控制器写 `/cmd_vel` 之前：
读上一拍实际速度作为 $v_c$，本拍控制器输出作为 $v_d$，算出的结果再写出去。**急停路径必须绕开平滑器**。

验证是否生效，看速度的一阶差分：

```bash
autolink channel echo /cmd_vel
autolink channel hz /cmd_vel
```

相邻两拍差值除以周期应不超过 `max_accel`。出现大跳变，说明平滑器不在链路里，或上游仍在直接写 `/cmd_vel`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 输出始终等于指令 | 类没有调用方，参数根本没被读 | 先确认接线 |
| 加速过程走弧线 | 未开 `scale_velocities`，逐轴独立限幅 | 打开统一 $\eta$ |
| 停在目标前 1 cm | 死区过大 | 降到 0.01 以下 |
| 上游断开后仍移动 | `velocity_timeout` 过大 | 降到 0.5 秒量级 |
| 配了参数进程也正常，行为不变 | 构造校验失败，对象半初始化 | 查启动日志里的 `AERROR` |
| 闭环输出随 odom 抖动 | 实测噪声被直接采纳 | 缩短 `odom_duration` 或改开环 |

## 小结

速度平滑用逐轴增量界把阶跃变成斜坡：加速用 `a/f`，减速用 `-d/f`，换向走减速分支。
`scale_velocities` 打开时三轴共用最保守的 $\eta$（≤1），缺省关闭则各轴独立限幅。
当前实现尚未接入控制链路，启用需要自己补三处接线，并让急停绕开。

## 延伸阅读

- 实现、校验与接入：[平滑器实现](smoother/01_velocity_smoother_impl.md)
- 控制整体链路：[控制架构](01_architecture.md)
- 到点与卡死判定：[检查器](02_checkers.md)
- 控制器输出的来源：[控制器总览](04_controller_algorithms.md)
