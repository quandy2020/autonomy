# 速度平滑器

控制器输出的是「这一拍想要的速度」，底盘需要的是「来得及执行的速度」。两者之间差的是加速度
与转向变化率的限制。`autonomy/control/utils/velocity_smoother.*` 提供这层限制，接口与 Nav2
的同名节点对齐。

这一节先说明一个当前状态：该实现已编译进 `autonomy::control`，但控制执行链路没有调用它。
`controller_server` 把控制器的输出交给 `native_command_gate` 做安全判定后直接写到 `/cmd_vel`，
中间没有平滑环节。需要平滑时必须自行构造并接入，详见下面的使用指南。

## 问题与适用场景

控制器的每拍输出是独立的，两拍之间可能出现 0.5 m/s 的跳变。轮式底盘无法在 50 ms 内完成这种
跳变，结果是打滑、里程计失真、电机大电流。平滑器把阶跃变成斜坡，斜率由加速度上限决定。

| 场景 | 结论 | 理由 |
|---|---|---|
| 大型底盘、重载 | 必需 | 惯性大，阶跃会打滑 |
| 载人平台 | 必需 | 加速度阶跃直接变成体感 |
| 小型差速底盘（TurtleBot 级） | 可选 | 驱动器本身常有斜坡 |
| 需要厘米级对位 | 谨慎 | 死区会吞掉微小指令 |
| 遥操作 | 建议 | 人手输出本身就是阶跃 |

## 数学原理

平滑的核心是「所有轴按同一个时间尺度变化」。设当前速度 $v_c$、指令 $v_d$、加速度上限 $a$、
减速度上限 $d$、周期 $\Delta t$，每个轴各自算一个所需时间比：

$$
\eta_i=
\begin{cases}
\dfrac{v_{d,i}-v_{c,i}}{a_i\,\Delta t} & v_{d,i}\ge v_{c,i}\\
\dfrac{v_{d,i}-v_{c,i}}{d_i\,\Delta t} & v_{d,i}<v_{c,i}
\end{cases}
$$

取 $\eta=\max_i \eta_i$（且不小于 1），再统一按比例插值：

$$
v_{i}=\begin{cases}
v_{c,i}+\dfrac{v_{d,i}-v_{c,i}}{\eta} & \eta>1\\
v_{d,i} & \eta\le 1\end{cases}
$$

取最大值而不是逐轴截断，是为了让线速度与角速度同时到位。逐轴截断会让机器人在加速过程中
走出一条曲率不断变化的弧线，取统一 $\eta$ 则保持曲率不变。

![阶跃与斜坡](images/fig_velocity_smoother.png)

虚线是控制器指令，实线是平滑输出。前半段的斜率等于 `max_accel`；后半段那个 0.04 m/s 的小
台阶被死区吞掉，输出保持为零。

死区作用是抑制电机嗡鸣，代价是失去厘米级微调能力：控制器要 1 cm/s，平滑器直接给 0，车停在
目标前。死区必须小于「最小有效对位速度」。

## 数据流与接口

```mermaid
flowchart LR
  A[/cmd_vel 原始指令] --> B[VelocitySmoother]
  C[里程计 /odom] --> B
  B --> D[/cmd_vel 平滑后]
  B --> E[速度超时判定]
```

| 方法 | 作用 |
|---|---|
| `findEtaConstraint` | 按当前值、指令值与加速度上限算出 $\eta$ |
| `applyConstraints` | 用 $\eta$ 插值出本拍输出 |
| `inputCommandCallback` | 接收 `Twist` 或 `TwistStamped` |
| `smootherTimer` | 按 `smoothing_frequency` 定时输出 |

| 输入 | 说明 |
|---|---|
| `Twist` / `TwistStamped` | 原始速度指令 |
| `nav_msgs/Odometry` | 闭环模式下用于取当前速度 |
| `velocity_timeout` | 超过该时间没有新指令则停车 |

## 参数

参数定义在 `control/proto/smoother_options.proto`，全部带内置默认值。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `smoothing_frequency` | double，20.0 | 平滑器输出频率，Hz | 与控制频率不一致时会出现空拍或重复 |
| `feedback` | string，`OPEN_LOOP` | 开环或闭环 | 闭环需要里程计，缺失时退化为开环 |
| `scale_velocities` | bool，false | 是否按比例缩放而非截断 | 打开后超限时保持方向不变、只缩幅值 |
| `max_velocity` | double[3]，{0.50, 0.0, 2.5} | 线速度与角速度上限 | 超过底盘能力时指令被硬截断 |
| `min_velocity` | double[3]，{-0.50, 0.0, -2.5} | 下限 | 设为 0 会禁止倒车 |
| `max_accel` | double[3]，{2.5, 0.0, 3.2} | 加速度上限 | 大于实际能力时仍会打滑 |
| `max_decel` | double[3]，{-2.5, 0.0, -3.2} | 减速度上限（负值） | 填正值会让减速方向算反 |
| `deadband_velocity` | double[3]，{0.0, 0.0, 0.0} | 死区 | 过大会吞掉对位指令 |
| `velocity_timeout` | double，1.0 | 指令超时，秒 | 过大时上游断了还在动 |
| `odom_topic` | string，`odom` | 里程计通道 | 闭环模式下名称不符会一直用旧速度 |
| `odom_duration` | double，0.1 | 里程计平滑窗口，秒 | 过大会把加速过程抹平 |

第三维是角速度；第二维（横向）对差速底盘恒为 0，全向底盘才使用。

## 使用指南

当前需要在控制链路里显式接入。一个最小用法是：

```cpp
using autonomy::control::proto::VelocitySmootherOptions;
using autonomy::control::utils::VelocitySmoother;

VelocitySmootherOptions options;      // 按 conf 填 max_accel 等
VelocitySmoother smoother(options);

double eta = smoother.findEtaConstraint(v_curr, v_cmd, max_accel, max_decel);
double v_out = smoother.applyConstraints(v_curr, v_cmd, max_accel, max_decel, eta);
```

接入点是控制器写 `/cmd_vel` 之前：读取上一拍实际速度作为 `v_curr`，用本拍控制器输出作为
`v_cmd`，算出的 `v_out` 再写出去。开环模式下 `v_curr` 取上一拍输出，闭环模式取里程计。

验证平滑是否生效，观察速度的一阶差分：

```bash
autolink channel echo /cmd_vel
autolink channel hz /cmd_vel
```

相邻两拍的差值除以周期，应当不超过 `max_accel`。若出现大跳变，说明平滑器没有接在正确的
位置，或者上游仍在直接写 `/cmd_vel`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 输出始终等于指令 | 未接入，或 `max_accel` 被设得很大 | 确认调用链，检查配置 |
| 加速过程走弧线 | 逐轴截断而非统一 $\eta$ | 用 `findEtaConstraint` 的最大值 |
| 停在目标前 1 cm | 死区过大 | 降到 0.01 以下 |
| 上游断开后仍移动 | `velocity_timeout` 过大或未实现 | 降到 0.5 秒 |
| 减速比加速快 | `max_decel` 填成正数 | 改成负值 |
| 闭环模式速度跳变 | 里程计通道名不符 | 核对 `odom_topic` |

## 小结

速度平滑用统一的时间尺度把阶跃变成斜坡，斜率即加速度上限。参数里最容易出错的是死区与减速
符号。当前实现尚未接入控制链路，启用需要显式构造并调用。

## 延伸阅读

- 控制整体链路：[控制架构](01_architecture.md)
- 到点与卡死判定：[检查器](02_checkers.md)
- 控制器输出的来源：[控制器总览](04_controller_algorithms.md)
