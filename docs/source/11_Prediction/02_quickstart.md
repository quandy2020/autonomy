# 快速开始

当前版本能跑运动模型，完整预测流水线还不能。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 能包含 `autonomy/common/motion_model/` 头文件 | 本页能跑的部分就是这个库 |
| C++17 及以上的编译环境 | 头文件用了 `std::optional` 与 `std::chrono` 字面量 |
| 接受「没有运行时进程」这个前提 | 预测流水线未接入，不会有进程产出轨迹 |

## 能跑的部分

运动模型是普通 C++ 模板类，可以直接在自己的代码里实例化并前向推演。下面这段与
`linear_motion_model_test.cpp` 里的用例同构，能直接编过：

```cpp
#include <chrono>
#include "autonomy/common/motion_model/linear_motion_model.hpp"
#include "autonomy/common/state_vector/common_states.hpp"

using autonomy::common::state_vector::ConstAccelerationXYYaw32;
using autonomy::common::motion_model::LinearMotionModel;

ConstAccelerationXYYaw32 state{ConstAccelerationXYYaw32::Vector::Ones()};
LinearMotionModel<ConstAccelerationXYYaw32> model{};
state = model.predict(state, std::chrono::milliseconds{100});
```

状态全 1、推 100 ms 之后，$x$、$y$、$\psi$ 都变成
$1 + 1\times0.1 + \tfrac12\times1\times0.1^2 = 1.105$——测试里断言的就是这个数。

3 个模型都在 `autonomy/common/motion_model/`：线性、差速、静止。它们的唯一消费者是
`common/state_estimation/` 里的 `KalmanFilter<MotionModelT, NoiseModelT>`：模型作为模板参数传进去，提供状态转移与雅可比。

这对组合本身**没有生产调用**：全仓只有它们自己的单测。所以「运动模型可直接用」指的是类能编、能跑单测，不是「运行时已有一条估计链路」。MPPI 控制器另有一套
`motion_models.hpp`，与这里不共用，也不受本页影响。

## 状态布局先对齐

模板参数要的是一个「状态类型」，不是一个任意结构体。常用两种：

| 状态类型 | 分量顺序 | 维数 | 配哪个模型 |
|---|---|---|---|
| `ConstAccelerationXY32` | X、X_VELOCITY、X_ACCELERATION、Y、Y_VELOCITY、Y_ACCELERATION | 6 | 线性模型（匀加速） |
| `ConstAccelerationXYYaw32` | 上述六项 + YAW、YAW_CHANGE_RATE、YAW_CHANGE_ACCELERATION | 9 | 线性模型（含朝向） |
| `ConstantVelocityAndTurnRate32` | X、Y、YAW、XY_VELOCITY、YAW_CHANGE_RATE | 5 | 差速模型 |

顺序即含义。把速度塞进 $X$ 的位置不会报类型错误——`GenericState` 只保证维数，取分量时才按名字
索引，所以错了会算出一串「看起来合理」的数。

## 不能跑的部分

| 想做的事 | 现状 |
|---|---|
| 启动预测进程并收到轨迹 | 流水线未接入，无输出 |
| 用配置选择预测算法 | 配置结构为空，无参数 |
| 评估预测精度 | 评估器未实现 |

看到「进程起来了」不代表「有预测输出」。判断方法是查输出通道是否存在。

## 数据流

当前没有可运行的进程，要用只能自己接线，四步：

| 步 | 做什么 | 现状 |
|---|---|---|
| 1 | 从跟踪取目标状态（位置、速度、角速度） | 跟踪侧有输出，需自行映射到上表的状态类型 |
| 2 | 填进 `GenericState` 的向量 | 手写 |
| 3 | 按 $N$ 个步长循环调用 `predict`，每步 $\Delta t$ 相同 | 库可用 |
| 4 | 把每步结果拼成轨迹发布或直接喂规划 | 未实现 |

第 3 步的 $\Delta t$ 用 `std::chrono` 传，内部按纳秒换算。传 100 表示 100 **纳秒**而不是 100 毫秒——
这是最容易错的一处，错了结果会差六个数量级。

## 验证

用已知输入验证外推结果，是当前唯一可做的验收：

| 输入 | 解析解 | 期望 |
|---|---|---|
| 静止（速度、加速度全 0） | $p(t)=p_0$ | 位置不变 |
| 匀速直线（$v$ 恒定、$a=0$） | $p(t)=p_0+vt$ | 与时间成正比 |
| 匀加速（$a$ 恒定） | $p(t)=p_0+vt+\tfrac12at^2$ | 100 ms 全 1 状态得 1.105 |
| 差速转弯（$v$、$\omega$ 恒定） | 圆弧 | 半径 $v/\omega$，弧长 $vt$ |

第三条就是现成测试的判据；第四条要用 `ConstantVelocityAndTurnRate32` 配差速模型，线性模型算不出弧。

![三种解析解与 100 ns 陷阱](images/fig_prediction_quickstart.png)

看三处：左边三格的点都落在解析解曲线上，说明状态布局和步长换算都没偏；第三格红点是现成单测断言的
1.105，虚线是「把加速度当 0」的结果，两者在 1 秒时差 0.5 m。底部那一条是另一种失败——同一行
`predict` 传 `100` 而不是 `milliseconds{100}`，位移从 0.105 m 变成 1e-7 m，编译和运行都不报错。

## 数值示例

以 1 米每秒、预测三秒为例：

| 模型 | 三秒后 | 说明 |
|---|---|---|
| 线性 | 前进 3 米 | 转角被忽略 |
| 差速（$\omega=0.5$ rad/s） | 沿半径 2 米的圆弧走 3 米 | 末端朝向转 1.5 rad |

若目标实际在转弯，线性模型的横向误差约为 $\tfrac12 v\omega t^2$——1 m/s、0.5 rad/s、3 秒时是
2.25 米，已经大于车身长度。这就是「预测越远越不可信」的具体量级。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 推演结果几乎不动 | $\Delta t$ 用了毫秒值但类型是纳秒 | 用 `std::chrono::milliseconds{…}` 让单位显式 |
| 结果差几个数量级 | $\Delta t$ 传成 100 当毫秒，实际是 100 ns | 同上 |
| 轨迹方向反了 | 状态分量顺序与模型约定不一致 | 按上表核对 `GenericState` 模板参数 |
| 转弯算成直线 | 用了线性模型 | 换 `ConstantVelocityAndTurnRate32` + 差速模型 |
| 编译报模板错误 | 传了自定义结构体而不是 `GenericState` 别名 | 用 `common_states.hpp` 里的类型 |
| 接了规划但没有效果 | 规划侧没有消费预测的接口 | 见[使用指南](04_usage.md)的数据流一节 |

## 何时可以开始用

| 条件 | 说明 |
|---|---|
| 已有稳定跟踪 | 否则输入抖动大于预测误差 |
| 场景低速 | 反应式避障已够用时，预测收益有限 |
| 已定义评估口径 | 否则无法判断是否变好 |

第三条最容易被跳过：没有评估，任何「看起来更聪明」的预测都无法验收。ADE 与 FDE 的定义见
[使用指南](04_usage.md)。

## 小结

当前版本可直接使用运动模型，不可直接使用预测流水线。动手前先对齐两件事：状态类型的布局、
$\Delta t$ 的单位。验证只需三种输入：静止、匀速、匀加速（或转弯）。

## 延伸阅读

- 模型细节与公式：[运动模型](06_motion_models.md)
- 接口位置与骨架：[架构](05_architecture.md)
- 误差分析与评估口径：[数学原理](03_math.md)
