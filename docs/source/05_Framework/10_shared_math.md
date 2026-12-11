# 共享数学与估计库

`autonomy/common/math` 有一百二十个文件，被控制、规划、定位三个域同时引用。这一页不逐个文件罗列，
只回答三个问题：哪些库真的在链路里、改它会影响谁、哪些看起来能用其实没人调。

全部编进 `autonomy_common` 这一个共享库。没有独立的数学库目标，也没有按需裁剪开关——只要链上
`autonomy_common`，这些符号就都在。

![在用的六个库与不在链路的八个模块](images/fig_shared_math.png)

左列是生产代码真的 `include` 过的，右列是只有单测或完全无人引用的。分界线决定改动风险：左列改一个
函数要跑控制与规划两套回归，右列改了不影响任何运行行为。

## 问题与适用场景

| 你要做的事 | 该用哪个 | 不该用哪个 |
|---|---|---|
| 把一串预测控制点变成平滑轨迹 | `math/bspline.hpp` | 不要自己写 de Boor |
| 算两点间满足最小转弯半径的路径 | `math/steering/` | 不要手推 Dubins 八种组合 |
| 位姿在 SE(3) 上的指数/对数映射 | `math/se3.hpp` | 不要用欧拉角串 |
| 车体里程计的松散耦合融合 | `common/kalman_filter`（Eigen 版） | 别用 `state_estimation` 的 CRTP 版 |
| 带约束的二次规划 | `math/miqp/`（DAQP） | `math/qp_solver/` 只有一个头文件，里面只有命名空间 |

## 三套容易混的东西

目录名相近，用途完全不同：

| 路径 | 它是什么 | 谁在用 |
|---|---|---|
| `common/math/` | 无状态的算法与几何工具 | 控制、规划、定位 |
| `common/kalman_filter/` | 用 `Eigen::MatrixXd` 直接算的卡尔曼滤波 | `localization/fusion` 的平面 EKF |
| `common/state_estimation/` | CRTP 模板版滤波器 + 噪声模型 + 观测模型 | 只有自己的测试 |

第三行最容易踩：它的接口设计更「现代」，但没有任何生产代码 include 它。同目录下的
`common/motion_model/` 三个运动模型也只被这个 CRTP 滤波器引用，形成一个自洽但孤立的单元。

## 曲线：ClampedCubicBSpline

三次 B 样条，结点向量两端各夹紧四个。夹紧的含义是**首末控制点被曲线精确穿过**，中间点只起牵引作用：

$$
C(u)=\sum_{i=0}^{n} N_{i,3}(u)\,Q_i,\qquad u\in[0,1]
$$

两端的四个结点都固定在 0 与 1，于是 $C(0)=Q_0$、$C(1)=Q_n$。只有四个控制点时结点是
$[0,0,0,0,1,1,1,1]$，这条曲线与 `bezier.hpp` 里的三次贝塞尔**完全相同**——测试里就是这么对比的。

两类结点都支持：缺省均匀，另有显式非均匀构造。SanD 用非均匀结点表达时间不均匀的参考，此时
「参数 $u$ 的导数」与「物理时间的导数」不再是一回事。

构造时缓存一至三阶导数曲线。`Evaluate` 与 `EvaluateDerivative` 读这份不可变缓存，不为每个采样点
重新分配样条存储；均匀与非均匀结点共用同一条缓存路径。

### StartControlPoints 的单位陷阱

这个函数反算前三个控制点，让曲线从指定的起始状态出发。参数说明里有一句必须记住的话：

| 传什么 | 单位 | 谁负责换算 |
|---|---|---|
| `position` | 与 `Q` 同 | 调用方 |
| `first_derivative` | 对 $u$ 的一阶导，**不是** m/s | 物理时间调用方乘 `duration` |
| `second_derivative` | 对 $u$ 的二阶导 | 物理时间调用方乘 `duration²` |

直接把速度（m/s）与加速度（m/s²）传进去，得到的曲线起点速度会差一个 $T$ 的因子。$T=2$ 秒时速度
只有预期的一半，而曲线看起来仍然平滑——这类错误只能靠数值对照发现。

该函数不改原曲线：它返回三个新控制点，调用方自己拷进新曲线并保留其余控制点与结点。它也不保证 jerk
连续，更不认证动力学或碰撞约束。

### 弧长重采样

`ResamplePolylineArcLength(points, n)` 把折线按**等弧长**重采样成 $n$ 个点，用于把任意路径喂给要求
固定点数的模型。两个边界：`n < 2` 会被抬到 2；输入为空返回空。

这件事和「按索引等间隔取点」不同：拐弯处点密、直线段点稀的路径，按索引取会让模型看到的速度分布失真。

## 转向：Dubins、Reeds–Shepp、回旋线

`math/steering/` 提供四类曲线：

| 类型 | 曲率 | 能否倒车 | 典型用途 |
|---|---|---|---|
| Dubins | 恒定（圆弧 + 直线） | 否 | 覆盖作业的条带连接 |
| Reeds–Shepp | 恒定 | 是 | 需要倒车进入的窄位 |
| 回旋线（Clothoid，CC） | 连续变化 | 依实现 | 要求曲率连续的平滑转弯 |
| 回旋线混合（HC） | 分段连续 | 依实现 | 折中方案 |

来源是三处上游：`steering_functions`（Apache-2.0）、OMPL 的 Dubins/Reeds–Shepp 实现、Inria 的
CC-Steer（BSD），许可证逐项列在 `steering/3rd-party-licenses.txt`。曲率协方差那一部分走
`autonomy::common::kalman_filter`。

当前唯一的生产消费者是 Fields2Cover 的转弯连接（六个文件）。换转向算法要连带核对它的到点姿态与
倒车标志，见[覆盖作业规划](../08_Planning/08_coverage_fields2cover.md)。

## SE(3) 与优化器

`se3.hpp` 是位姿群的模板实现：内部存三向量平移加单位四元数，构造参数顺序是 `(translation, rotation)`，
与 `transform::Rigid3` 一致。`FromTwist` 与 `ToTwist` 实现标准的 SE(3) 指数与对数，旋转部分带 SO(3)
的左雅可比；旋转向量转换走 `so3.hpp`。Atlas 的位姿、相机模型与回环都用它。

`miqp/` 是 vendored 的 DAQP（MIT），源码按 C++ 编译。两个用处：Sando 的分层轨迹优化、NeuPAN 的
NRMP。它的调用约定是「调用方拥有结果内存」——`DAQPResult::x` 与 `lam` 要由外层释放，泄漏点通常在这里。

## 关键常量与容差

这一层没有运行期参数文件，行为由常量与调用方传入的容差决定。改动前先确认谁依赖它们：

| 项 | 值 | 影响 |
|---|---|---|
| 夹紧结点数 | 两端各 4 | 决定首末点是否被穿过；改它等于换曲线类型 |
| 导数缓存阶数 | 1–3 | 三阶以上要现算，不再命中缓存 |
| 重采样最小点数 | 2 | 小于 2 的请求被抬到 2，不会返回单点 |
| SE(3) 四元数归一化 | 由构造函数保证 | 传未归一化四元数会得到错误的旋转 |
| `EvaluateDerivative` 参数顺序 | `(order, parameter)` | 阶数在前；写反会编译错或得到无意义的数 |

## 使用指南

一个能直接编过的最小用法：

```cpp
#include "autonomy/common/math/bspline.hpp"

using autonomy::common::math::ClampedCubicBSpline;

std::vector<Eigen::Vector3d> controls = /* N 个控制点，N >= 4 */;
ClampedCubicBSpline<Eigen::Vector3d> spline(controls);

const Eigen::Vector3d p = spline.Evaluate(0.5);
const Eigen::Vector3d v = spline.EvaluateDerivative(1, 0.5);  // 阶数在前，参数在后
```

要做物理时间跟踪，推荐按这个顺序：先建曲线，再用 `StartControlPoints` 反算起点三控制点，最后用
`TimedBSpline` 保存时间语义。别把时间信息塞进控制点本身——曲线是几何对象，时间属于执行身份。

改动这一层的验证不是跑全栈，而是跑它自己的单测：`math/` 下有 19 个 `*_test.cpp`，覆盖贝塞尔与
样条的等价性、转向几何、SE(3) 往返、矩阵运算与多项式求根。改完先跑这一组，再看下游域。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 曲线起点速度只有一半 | 把 m/s 直接传给了 `StartControlPoints` | 乘 `duration`；加速度乘 `duration²` |
| 首点没被穿过 | 用了非夹紧结点，或控制点少于 4 个 | 确认构造用的是夹紧版本 |
| 非均匀结点下导数尺度不对 | 把参数导数当物理时间导数 | 用 `TimedBSpline` 做时间缩放 |
| 编译报 `qp_solver` 相关符号缺失 | 那个目录只有一个头文件，函数没有实现 | 改用 `miqp/`（DAQP） |
| 接了 CRTP 滤波器但没有输出 | 它只有单测，没有装配代码与通道 | 自己补状态来源、噪声参数与输出 |
| DAQP 结果内存泄漏 | 没释放 `DAQPResult::x` 与 `lam` | 调用方负责释放 |
| 换转向算法后覆盖路径穿田界 | 新算法的到点姿态或倒车标志不匹配 | 核对 Fields2Cover 的校验分支 |

## 小结

这一层真正在跑的是六个库：样条、转向、SE(3)、Eigen 版卡尔曼滤波、DAQP、多边形几何。它们各自只有一个
或少数几个消费者，改动半径清晰。另有一批模块只有单测——`qp_solver` 只有一个头文件，`state_estimation`
与 `motion_model` 互为配套但无人装配，`bezier`、`hermite_spline`、`curve_fitting`、`aaboxkdtree2d`
与两个信号处理目录都没有生产引用。往后加功能前，先确认要复用的那个模块是左列还是右列。

## 延伸阅读

- 样条怎么被执行层使用：[SanD 的物理时间轨迹与执行安全](../09_Control/controller/08_sand_execution_safety.md)
- 转向曲线怎么进覆盖作业：[覆盖作业规划（Fields2Cover）](../08_Planning/08_coverage_fields2cover.md)
- 平面 EKF 的融合模型：[里程计融合（平面 EKF）](../06_Localization/09_odometry_fusion.md)
- 运动模型与预测能力边界：[运动模型](../11_Prediction/06_motion_models.md)
- 优化器与共享组件的分布：[优化器地图](13_solver_landscape.md) · [共享组件清单](14_shared_inventory.md)

接下来读：[观测契约：只读视图与损失记账](11_observation_contract.md)。
