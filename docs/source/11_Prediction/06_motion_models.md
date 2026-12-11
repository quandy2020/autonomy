# 运动模型

运动模型是当前预测域唯一可直接使用的实质能力。它不是控制器的代码：唯一引用它的是
`common/state_estimation/` 的 `KalmanFilter<MotionModelT, NoiseModelT>`，而那个滤波器只有单测。MPPI 控制器另有一套。三个模型都
在 `autonomy/common/motion_model/`：线性、差速（匀速加恒定转向率）、静止。接口用 CRTP 静态
多态，没有虚调用。

## 问题与适用场景

外推一个目标要回答两个问题：用哪个模型、推多久。模型选错（用直线推转弯）误差会随位移线性
增长；推得太久，误差会超过预测本身的价值。这两件事都有明确的量级，可以算出来，不必凭感觉。

| 场景 | 结论 | 理由 |
|---|---|---|
| 目标直行、远距离粗估 | 线性模型 | 计算最省，一次矩阵乘 |
| 目标转弯、近距离精推 | 差速模型 | 闭式圆弧，无积分误差 |
| 目标已停稳 | 静止模型 | 避免虚假外推 |
| 速度估计不可靠 | 静止模型 | 保守优于发散 |
| 目标做机动变向 | 分段外推 | 单一模型无法表达加速度突变 |

## 数学原理

接口只有两个方法，都是模板方法，转发到派生类的 `crtp_*` 实现：

| 方法 | 语义 |
|---|---|
| `predict(state, dt)` | 前向推演 $dt$ 后的状态 |
| `jacobian(state, dt)` | 对状态的雅可比，供滤波与线性化使用 |

### 差速模型

状态取 $(x, y, \theta, v, \omega)$，$v$ 与 $\omega$ 在推演中保持不变（匀速、恒定转向率）。
$\omega$ 不为零时位置沿圆弧走：

$$
x'=x+\frac{v}{\omega}\bigl[\sin(\theta+\omega t)-\sin\theta\bigr],\qquad
y'=y+\frac{v}{\omega}\bigl[\cos\theta-\cos(\theta+\omega t)\bigr]
$$

$$
\theta'=\theta+\omega t,\qquad v'=v,\qquad \omega'=\omega
$$

$\omega$ 小于阈值时上式退化为直线，源码用 `abs_eq_zero(w, kEpsilon)` 分支处理：

$$
x'=x+v t\cos\theta,\qquad y'=y+v t\sin\theta
$$

这个分支不只是数值保护。$\omega\to0$ 时 $v/\omega\to\infty$ 而括号内趋于 0，直接相除会丢精度；
分支写法在直行时完全避开除法。

### 线性模型

线性模型只处理「各变量相互独立」的情形，此时雅可比就是状态转移矩阵。实现按三元组
$(\text{位置},\text{速度},\text{加速度})$ 分块，每块是常加速度转移矩阵：

$$
\Phi(\Delta t)=\begin{bmatrix}
1 & \Delta t & \tfrac12\Delta t^2\\
0 & 1 & \Delta t\\
0 & 0 & 1
\end{bmatrix},\qquad
J=\operatorname{diag}\bigl(\Phi,\Phi,\ldots\bigr)
$$

推演就是一次乘法 $x'=Jx$。这也解释了它的局限：它假设每个变量都按常加速度演化，**没有**
$\cos\theta$/$\sin\theta$ 的耦合，因此航向变化不会影响位置。转弯场景必须用差速模型。

### 静止模型

`predict` 原样返回输入的引用，`jacobian` 返回单位阵。它的价值在于给出「零误差外推」的基线：
当你不知道目标会不会动时，停在原地是唯一不会被证伪的预测。

![三种模型的外推对比](images/fig_motion_models.png)

把这件事算成表，初始 $v=0.5$ m/s、$\omega=0.4$ rad/s、$\theta_0=0$，每行都是闭式解：

| 推演 $t$ | 终点轴向 | 弧线终点 | 直线估计 | 偏差 |
|---|---|---|---|---|
| 0.5 s | 0.200 rad | (0.2483, 0.0249) | (0.250, 0) | 2.50 cm |
| 1.0 s | 0.400 rad | (0.4868, 0.0987) | (0.500, 0) | 9.96 cm |
| 2.0 s | 0.800 rad | (0.8967, 0.3791) | (1.000, 0) | 39.29 cm |

偏差不是线性增长：转向角越大，直线估计越像切弦。推 1 秒差 10 cm 还能当余量；
推 2 秒差 39 cm，已经超过一个车身宽度。这就是下表「推得太久」一行的量化凭据。

同一初始状态（$v=0.8$ m/s、$\omega=0.5$ rad/s）推 3 秒：差速模型走出一段 1.5 rad 的圆弧，
线性模型（加速度取零，即常速度那一档）直着走出 2.4 m，两者终点相距 1.69 m——相当于位移
的 70%。这条数字就是「用直线推转弯」的误差量级，不是估计，是闭式解。

## 数据流与接口

| 项 | 内容 |
|---|---|
| 基类 | `MotionModelInterface<Derived>` |
| 多态方式 | CRTP，`impl().crtp_predict(...)` |
| 状态类型 | `common::state_vector::GenericState` 的实例 |
| 时间参数 | `std::chrono::nanoseconds` |
| 精度 | 每个状态都有 32 位与 64 位版本 |

已显式实例化的状态类型（`linear_motion_model.cpp` 中逐个 `template class`）：

| 状态 | 含义 |
|---|---|
| `ConstAccelerationXY32/64` | 平面位置、速度、加速度 |
| `ConstAccelerationXYZ32/64` | 三维位置、速度、加速度 |
| `ConstAccelerationXYYaw32/64` | 平面位置加航向 |
| `ConstAccelerationXYZYaw32/64` | 三维位置加航向 |
| `ConstAccelerationXYZRPY32/64` | 三维位置加完整姿态 |

用未实例化的状态类型会得到链接错误，而不是编译错误——这是模板显式实例化的常见现象。

## 参数

三个模型都没有可调参数，只有使用时的三个量：

| 量 | 取值 | 影响 | 调错的后果 |
|---|---|---|---|
| `dt` | 控制周期，常用 0.05 s | 单步推演时长 | 与实际控制周期不一致时轨迹与执行脱节 |
| 步数 $H$ | 由调用方决定 | 总时域 $H\cdot dt$ | 超过 5 s 后误差通常大于收益 |
| 状态精度 | float32 / float64 | 数值精度 | 长链推演用 32 位会累积舍入误差 |

`kEpsilon` 是差速模型内部判定「$\omega$ 视为零」的阈值，不是可配置项。改它需要改源码，且会影响
雅可比的一致性，不建议动。

## 使用指南

```cpp
#include "autonomy/common/motion_model/differential_drive_motion_model.hpp"

using autonomy::common::motion_model::CvtrMotionModel;
using State = autonomy::common::state_vector::ConstAccelerationXYYaw32;

CvtrMotionModel<float> model;          // 匀速 + 恒定转向率
State s;
s.at<X>() = 0.0f;  s.at<Y>() = 0.0f;  s.at<YAW>() = 0.0f;
s.at<XY_VELOCITY>() = 0.8f;
s.at<YAW_CHANGE_RATE>() = 0.5f;

const auto step = std::chrono::milliseconds(50);
auto next = model.predict(s, step);     // 推 50 ms
```

连续推演时不要每次都从初始状态重算——$H$ 步推演就是把 `predict` 调用 $H$ 次，每次用上一次的
输出。这也是 MPPI 采样 2000 条 × 48 步的全部开销来源。

选模型的判据只有一条：**航向会不会变**。会变就得用差速；不变才用线性。速度估计的方差
超过某个量级时，改用静止。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 轨迹穿墙 | 用线性模型推转弯目标 | 换差速模型 |
| 弧线抖动 | $\omega$ 估计噪声大 | 对 $\omega$ 做时间滤波，或用静止模型 |
| 直行轨迹偏移 | $\omega$ 有偏置，被差速模型放大 | 先标定零偏 |
| 链接错误：未定义符号 | 状态类型未显式实例化 | 换用已实例化类型，或在 cpp 里加实例化 |
| 长链推演误差大 | 用 float32 且步数多 | 改用 64 位状态 |
| 推演结果与执行不符 | `dt` 与控制周期不一致 | 用同一个周期值 |

## 小结

三个模型对应三种运动假设，公式都是闭式的，没有积分误差。差速模型的退化分支与线性模型的分块
转移矩阵是两处实现细节；选型的唯一判据是航向是否变化。这套代码的服务对象是卡尔曼滤波，
控制器不用它——写自己的采样时别照抄这里的状态量。

## 延伸阅读

- 状态向量定义：[数学原理](03_math.md)
- 控制器自己的采样模型：[控制器总览](../09_Control/04_controller_algorithms.md)
- 预测域当前实现范围：[预测概览](01_overview.md)

接下来读：[预测综述](07_survey.md)。
