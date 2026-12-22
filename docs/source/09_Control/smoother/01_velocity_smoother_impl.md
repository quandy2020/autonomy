# 速度平滑器的算法与接线现状

`VelocitySmoother` 用加速度上限把阶跃的速度指令削成一段斜坡。这一页讲清它的算法、参数与校验规则，
也讲清一件容易被文档误导的事：**这个类目前没有任何调用方**，当前的速度输出并不经过它。

## 现状：算法齐备，接线为空

| 项 | 是否存在 | 证据 |
|---|---|---|
| 类定义与实现 | 有 | `autonomy/control/utils/velocity_smoother.{hpp,cpp}` |
| 选项 proto | 有 | `autonomy/control/proto/smoother_options.proto` 的 `VelocitySmootherOptions` |
| 参与编译 | 是 | `autonomy/control/CMakeLists.txt` 用 `GLOB_RECURSE *.cpp` 收源文件，只排除 `main.cpp` 与 `_test.cpp` |
| 被实例化 | 否 | 全仓检索 `VelocitySmoother`，除自身文件外无引用 |
| 订阅与发布 | 否 | `inputCommandCallback`、`inputCommandStampedCallback`、`smootherTimer` 都是 `protected`，从未绑定；类内没有 writer |

所以「平滑」在当前运行栈里由别处完成：控制插件自己的速度限制，以及原生执行通道的准入
（`ControllerServer::PublishVelocity` 在 `native_io_` 存在时会调 `publish_command`，被拒绝就改写零速并抛出）。
本页后半段给出接入前必须处理的三件事。

## 算法

每一拍取三个轴（$x$、$y$、$\theta$）各自独立的当前值与指令值，按下面的规则推进一拍：

$$
v_k = v_{k-1} + \mathrm{clamp}\big(\eta\,(v_{\text{cmd}} - v_{k-1}),\ \Delta_{\min},\ \Delta_{\max}\big)
$$

步长上下限由处在加速还是减速决定，判据是**指令绝对值是否在变大、且两者同号**：

| 分支 | 判据 | $\Delta_{\max}$ | $\Delta_{\min}$ |
|---|---|---|---|
| 加速 | $\lvert v_{\text{cmd}}\rvert \ge \lvert v_{k-1}\rvert$ 且 $v_{k-1} v_{\text{cmd}} \ge 0$ | $a / f$ | $-a / f$ |
| 其余（减速、换向） | 上式不成立 | $-d / f$ | $d / f$ |

$a$ 是 `max_accel`，$d$ 是 `max_decel`（负数），$f$ 是 `smoothing_frequency`。换向走减速分支：
从 $+0.3$ 退到 $-0.1$ 时，$v_{k-1}v_{\text{cmd}} < 0$，用的是刹车斜率而不是加速斜率。

$\eta$ 是 `scale_velocities` 打开时的整体缩放：三轴各算一个「按本轴限幅刚好不超」的比例，取偏离 1 最远的那个，
三轴同时用这个比例推进。效果是转弯时线速度会主动让步，而不是先转完再追。

## 三个容易被写错的细节

![平滑器的算法四步与接线现状](../images/fig_smoother_chain.png)

左列是算法本身的四步，右列是接线现状：类里没有节点、没有订阅、没有发布，也就没有第五步。
图上标的默认值都来自 proto 注释与代码兜底，可直接对照下面的参数表。

| 细节 | 实际情况 | 写错的后果 |
|---|---|---|
| 步长分母 | 是配置项 `smoothing_frequency`（缺省 20），不是控制器周期 | 控制器改到 10 Hz 而这里仍 20 Hz，实际加速度只有设定的一半 |
| 减速斜率 | `max_decel` 是**负数**，代码取 $-d/f$；缺省绝对值与 `max_accel` 相等 | 填正数会触发校验错误，对象半初始化 |
| 死区位置 | 在限幅与加速度约束之后，且**不回写**内部状态 | 内部 `last_cmd_` 保留死区前的值，小指令会持续累积 |

第三条最隐蔽：`last_cmd_` 在死区之前就被赋值，死区只削输出。开环下持续收到 $0.02$ 米每秒、
而死区是 $0.03$ 时，输出一直是 0，内部值却已经累积到 $0.02$；等指令升到 $0.05$，第一拍的输出是
$0.02$ 加上一个步长，而不是从 0 重新爬——起步的斜坡被吃掉了一段。

## 数据流与接口

输入是一条目标 twist，输出是同一帧上的受限 twist；平滑器不产生新通道，只在原指令上改数值。

| 环节 | 开环（`OPEN_LOOP`，缺省） | 闭环（`CLOSED_LOOP`） |
|---|---|---|
| 当前值来源 | 上一拍的 `last_cmd_`，第一拍为零 | `OdomSmoother` 在 `odom_duration` 窗口内对实测 twist 做滑动平均 |
| 超时保护 | 距上一条指令超过 `velocity_timeout` 后，若此前已停则直接返回，否则改发一条零速指令 | 同左 |
| 输出 | 三个轴分别回填到 `TwistStamped` | 同左 |

闭环读的是实测速度，能把底盘跟不上指令的那部分吃掉，代价是 odom 噪声会直接进输出；`odom_duration`
越长越平滑、滞后越大，缺省 0.1 秒。

## 参数

全部字段在 `VelocitySmootherOptions` 里。proto3 的数值缺省是 0，因此「缺省值」实际由构造函数兜底，
下表给出的是**代码里真正生效的值**。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `smoothing_frequency` | double，20.0（≤0 时回落 20.0） | 步长分母，Hz | 与控制器频率不一致时，实际加速度与设定不符 |
| `feedback` | string，`"OPEN_LOOP"` | 当前值取指令还是取实测 | 写错字符串直接 AERROR 并返回，对象半初始化 |
| `scale_velocities` | bool，false | 三轴共用最保守的 $\eta$ | 打开后转弯会降线速度，直线段不受影响 |
| `max_velocity` | 3 元数组，`{0.50, 0.0, 2.5}` | 指令先被夹到这个上限内（x、y、θ） | y 缺省上限为 0，差速底盘本来就不该有横向速度 |
| `min_velocity` | 3 元数组，`{-0.50, 0.0, -2.5}` | 下限 | 填正数触发校验错误 |
| `max_accel` | 3 元数组，`{2.5, 0.0, 3.2}` | 加速斜率，单位量纲/秒² | 填负数触发校验错误 |
| `max_decel` | 3 元数组，`{-2.5, 0.0, -3.2}` | 减速斜率，必须为负 | 填正数触发校验错误；缺省绝对值与加速相同 |
| `odom_topic` | string，`"odom"` | 闭环时订阅的里程计 | 只有 `CLOSED_LOOP` 用得到 |
| `odom_duration` | double，0.1 s（≤0 回落 0.1） | 实测速度的滑动平均窗口 | 调大更平滑、滞后更大 |
| `deadband_velocity` | 3 元数组，`{0.0, 0.0, 0.0}` | 输出绝对值小于该值即置零 | 全 0 不生效；调太大会吞掉对位时的微调 |
| `velocity_timeout` | double，1.0 s（≤0 回落 1.0） | 指令超时判据 | 调太大会在指令断流后继续走 |
| `use_realtime_priority` | bool，false | 声明用实时优先级 | 本类没有读取点，改了不改变行为 |

`use_realtime_priority` 在 proto 里有，但 `VelocitySmoother` 的实现里没有任何读取点（控制器自身另有同名字段，
两处不是一个东西）。看到它就想「开了会实时」是错的。

## 构造期校验

构造时逐轴检查五项，任一项不满足就打一条 `AERROR` 然后 `return`：

| 检查 | 触发条件 |
|---|---|
| 减速符号 | `max_decel > 0`，提示必须为负 |
| 加速符号 | `max_accel < 0` |
| 速度下限符号 | `min_velocity > 0` |
| 速度上限符号 | `max_velocity < 0` |
| 上下限关系 | `min_velocity > max_velocity` |
| 数组长度 | 五个三元数组里任一长度不是 3 |

这些检查排在 `odom_topic_`、`open_loop_` 等字段赋值**之前**，而 `return` 只是退出构造函数。
结果是对象被构造出来、但 `open_loop_` 保持未初始化的内存值、`odom_smoother_` 为空指针。
如果之后调 `smootherTimer()`，闭环分支会解引用空指针。**配置校验失败必须当作致命错误处理**，
不能只看进程是否还活着。

## 使用指南

要把它接进运行栈，需要补上三处，缺一不可：

| 缺的部件 | 做法 | 注意 |
|---|---|---|
| 输入 | 订阅 `cmd_vel`（`Twist` 或 `TwistStamped`），把消息存进 `command_` | 回调目前是 `protected`，来自定义一个外壳或调整可见性 |
| 节拍 | 用 `smoothing_frequency` 注册定时器调用 `smootherTimer()` | 周期必须等于配置的频率，否则步长与实际周期脱节 |
| 输出 | 在 `smootherTimer()` 末尾把结果写给 writer | 现在函数算完就结束，没有发布语句 |

放置位置按用途定：接在控制器之后、发布之前，平滑的是最终速度；接在任务层与控制器之间，平滑的是
控制器输入。**急停路径必须绕开它**——把安全停止也送进平滑器，刹停会被拉成一斜坡。

## 最小代码示例

两个限幅函数都是 `public`，可以不接节点单独验证：

```cpp
#include "autonomy/control/utils/velocity_smoother.hpp"

int main() {
  autonomy::control::proto::VelocitySmootherOptions opt;
  opt.set_smoothing_frequency(20.0);   // 步长按 20 Hz 折算
  opt.add_max_accel(1.0);
  opt.add_max_decel(-1.0);

  autonomy::control::utils::VelocitySmoother smoother(opt);

  double v = 0.0;
  for (int k = 0; k < 16; ++k) {
    double eta = smoother.findEtaConstraint(v, 0.8, 1.0, -1.0);
    if (eta <= 0.0) eta = 1.0;         // -1 表示本拍不超限
    v = smoother.applyConstraints(v, 0.8, 1.0, -1.0, eta);
  }
  // 16 拍后 v == 0.8；每拍上限 1.0 / 20 = 0.05
  return v > 0.79 ? 0 : 1;
}
```

`eta` 在 `scale_velocities` 打开时用来让三轴共用一个缩放；单轴验证直接传 1.0 即可。
输入回调与 `smootherTimer()` 是 `protected`，接进运行栈要自定义外壳，见上一节的清单。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 配了参数但速度没变化 | 类没有调用方，参数根本没被读 | 先确认接线，再调参 |
| 进程正常但行为异常 | 构造校验失败，对象半初始化 | 查启动日志里的 `AERROR` |
| 改控制器频率后加速变慢 | `smoothing_frequency` 没跟着改 | 两个频率一起调 |
| 对位时不动 | 死区大于指令 | 减小 `deadband_velocity` |
| 指令断流后仍在走 | `velocity_timeout` 太大 | 降到 1 秒量级或更短 |
| 闭环输出抖动 | odom 噪声被直接采纳 | 缩短 `odom_duration`，或改开环 |

## 数值示例

20 Hz、`max_accel` 取 $1.0$、目标 $0.8$ 米每秒、从静止起步：

| 拍 | 输出速度 | 说明 |
|---|---|---|
| 1 | 0.05 | 每拍上限 $1.0/20 = 0.05$ |
| 8 | 0.40 | 线性上升 |
| 16 | 0.80 | 到目标，此后不再增长 |

从静止到 0.8 米每秒用 16 拍、0.8 秒。减速同理，只是斜率由 `max_decel` 的绝对值决定。

## 小结

`VelocitySmoother` 的算法是完整的：逐轴加速度限幅、加速与减速分斜率、可选的整体缩放、末端死区。
但它只有算法，没有接线——没有节点、没有订阅、没有发布，也没有任何调用方。当前的速度输出由
`ControllerServer` 直接写出。要用它，得自己补输入、节拍与输出三处，并让急停绕开。

## 延伸阅读

- 平滑器的定位与上下游：[速度平滑器](../03_velocity_smoother.md)
- 控制器如何算速度：[控制器总览](../04_controller_algorithms.md)
- 输出与原生准入：[控制架构](../01_architecture.md)
