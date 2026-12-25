# 数学原理

预测的数学只有两件事：状态如何随时间演化，误差如何随时间增长。前者由模型决定，后者决定
「推多远还有意义」。三个模型的闭式推导在[运动模型](06_motion_models.md)里展开，本页只补齐
两件容易被含糊带过的东西：三种模型用的状态量并不相同，以及误差的两条通道涨得不一样快。

![速度误差线性增长，模型失配平方增长](images/fig_prediction_error.png)

左图两条曲线对应两类误差来源：速度估得不准是线性项，模型没建到的加速度是平方项。右图三条
结论是读这张图的顺序——先看有没有加速度，再定预测时长，最后才谈多条轨迹。

## 三个模型与两条误差通道

本页给出预测链路上的三个运动模型与两条误差通道。模型不是越复杂越好：外推窗口与角速度估计往往比模型选择更影响结果。

### 状态量并不通用

三个模型都实现 `predict(state, dt)` 与 `jacobian(state, dt)`，但接受的状态类型不同。选模型
之前先确认手里的状态装不装得进去：

| 模型 | 状态 | 维度 | 谁在用 |
|---|---|---|---|
| `DifferentialDriveMotionModel` | $(x, y, \theta, v, \omega)$ | 5 | 差速底盘前向仿真 |
| `LinearMotionModel` | `ConstAcceleration*` 系列 | 6 / 9 / 12 / 18 | 卡尔曼滤波的状态转移 |
| `StationaryMotionModel` | 任意 `GenericState` | 不限 | 目标已停稳 |

线性模型只对「每个变量都带位置、速度、加速度三项」的状态成立，源码在 `crtp_jacobian` 里按
每 3 维一块填矩阵，并显式实例化了八个状态：
`ConstAccelerationXY`、`XYZ`、`XYYaw`、`XYZYaw`、`XYZRPY`，各有 32 位与 64 位两版。传一个
不满足三元组约定（含 `θ, v, ω` 的差速状态）的状态进去，编译期不会拦，运行期矩阵会错位。

### 线性模型：分块常加速度

线性模型的「线性」指对状态是线性映射，不是「匀速」：

$$
\mathbf{x}_{k+1} = \Phi(\Delta t)\,\mathbf{x}_k ,\qquad
\Phi = \operatorname{diag}\bigl(\Phi_3, \Phi_3, \dots\bigr) ,\qquad
\Phi_3 = \begin{bmatrix}
1 & \Delta t & \tfrac12 \Delta t^{2}\\
0 & 1 & \Delta t\\
0 & 0 & 1
\end{bmatrix}
$$

雅可比就是 $\Phi$ 本身，与状态无关；预测一步只需一次矩阵乘。这也解释了它为什么适合放进
滤波器：转移矩阵可预先算好。

### 差速模型：闭式圆弧

$$
x'=x+\frac{v}{\omega}\bigl[\sin(\theta+\omega t)-\sin\theta\bigr],\qquad
y'=y+\frac{v}{\omega}\bigl[\cos\theta-\cos(\theta+\omega t)\bigr],\qquad
\theta'=\theta+\omega t
$$

$\lvert\omega\rvert < 10^{-5}$ 时走直线分支（源码常量 `kEpsilon = 0.00001F`），直行时不触发
除法。这个分支不是可选的数值保护：$\omega\to 0$ 时 $v/\omega\to\infty$ 而括号内趋于 0，
直接相除会丢有效位。

### 误差的两条通道

位置误差可以拆成两项相加：

$$
\sigma_p(t) \;\approx\; \underbrace{\sigma_v\,t}_{\text{速度估计}}
\;+\; \underbrace{\tfrac12\,\sigma_a\,t^{2}}_{\text{未建模加速度}}
$$

两项的交叉点在

$$
t^{\ast} = \frac{2\sigma_v}{\sigma_a}
$$

之后平方项占主导。这一点比「误差随时间增大」有用得多：它说明预测时长该按**加速度不确定度**
来定，而不是按经验拍一个五秒。

反过来用就是误差预算：要求 $T$ 秒后位置误差不超过 $e$，可容忍的加速度不确定度是

$$
\sigma_a\le\frac{2\,(e-\sigma_v T)}{T^{2}} ,\qquad e>\sigma_v T
$$

取半车宽 $e=0.35$ m、$\sigma_v=0.1$ m/s、$T=2$ s，得 $\sigma_a\le0.075$ m/s²。本页示例的
$\sigma_a=0.3$ 已超预算 4 倍，2 秒末端误差 0.80 m——与表中一致。若 $e\le\sigma_vT$，再好的
加速度模型也救不回来：仅速度项就用完了全部预算。

## 数据流与接口

预测只消费目标轨迹、输出未来位姿，不写任何控制指令：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["目标当前状态：位置、速度、角速度"] --> B["选模型：线性 / 差速 / 多模态"]
  B --> C["按步长外推 N 步"]
  C --> D["预测位姿序列"]
  D --> E["规划器按预测窗口消费"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,E process
  class A,D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 缺了会怎样 |
|---|---|---|
| 位置与朝向 | 目标当前位姿 | 无法建立初始条件 |
| 速度 | 线速度，米每秒 | 退化为中心不动 |
| 角速度 | 弧度每秒 | 只能走直线 |
| 预测步数与步长 | 决定窗口长度 | 窗口过短等于不做预测 |

| 输出 | 内容 | 说明 |
|---|---|---|
| 预测位姿序列 | 每步一个位姿 | 只含几何，不含概率时按单峰处理 |
| 误差指标 | ADE / FDE | 离线评估用，不在线计算 |

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| 模型 | 枚举，差速或线性 | 决定轨迹形状 | 用线性模型跟转弯目标会系统性偏内 |
| 预测步数 $N$ | 整数，按规划窗口定 | 外推长度 | 过大时末端误差按 $t^2$ 放大 |
| 步长 $\Delta t$ | 秒，通常 0.1 | 离散间隔 | 与控制器周期不一致时对不齐 |
| 角速度上限 | 弧度每秒 | 防止病态外推 | 缺失时大角速度会画出巨大圆弧 |

## 使用指南

先按目标类型选模型，再用误差指标定窗口：

```text
行人：差速模型 + 1 到 2 秒窗口
车辆：差速模型 + 2 到 3 秒窗口
静止目标：线性模型即可
```

窗口长度比模型选择更值得先调：横向偏差约 $\tfrac12 v\omega t^2$，把 $t$ 从 2 秒砍到 1 秒，误差降到
四分之一。评估用 ADE（逐步平均）与 FDE（末步），两者一起看才能区分「整体偏」与「末端崩」。

## 数值示例

取 $\sigma_v = 0.1\ \mathrm{m/s}$、$\sigma_a = 0.3\ \mathrm{m/s^2}$（量级示例，不是标定值）：

| 预测时长 | 速度项 | 加速度项 | 合计 | 判读 |
|---|---|---|---|---|
| 1 s | 0.10 m | 0.15 m | 0.25 m | 小于半车宽，可用 |
| 2 s | 0.20 m | 0.60 m | 0.80 m | 已超半车宽 |
| 4 s | 0.40 m | 2.40 m | 2.80 m | 只能作粗估 |
| 6 s | 0.60 m | 5.40 m | 6.00 m | 不如按静止处理 |

按 0.35 m 半车宽算，$t^{\ast}=0.67\ \mathrm{s}$，误差在 1.2 s 越过半车宽。若目标确实匀速
直线走、加速度项为 0，同样 5 s 只有 0.5 m——**同一份外推，结论完全取决于有没有加速度**。

## 多模态

单一轨迹无法表达「可能直行也可能左转」。理论上用若干条轨迹加权重：

$$
p(\tau) = \sum_{i} w_i\, p(\tau \mid \text{mode}_i), \qquad \sum_i w_i = 1
$$

:::{note}
**多模态在 `autonomy/prediction/` 里没有实现。** `predictor/` 只有 README，proto 是空 message。
本节只说明公式与选型依据，不要据此判断仓库已有该能力。
:::

## 失效条件

| 条件 | 后果 |
|---|---|
| 跟踪输入抖动 | 速度估计噪声大，线性项被放大 |
| 目标突然转向或起步 | 加速度项接管，平方增长 |
| 用差速状态喂线性模型 | 矩阵按每 3 维分块，维度错位 |
| 预测时长超过 $2\sigma_v/\sigma_a$ 仍按线性估误差 | 低估一个数量级 |

前两条属数据问题，后两条属使用问题。四条都不会报错。

## 小结

演化由模型决定，可信度由误差增长决定。三种模型的状态量不同，不能互换；误差分成线性与平方
两条通道，交叉点是 $2\sigma_v/\sigma_a$，预测时长应按它和车身尺度一起定，而不是取固定值。

## 延伸阅读

- 三种模型的闭式推导与参数：[运动模型](06_motion_models.md)
- 当前可用边界：[概览](01_overview.md)
- 规划如何消费：[使用指南](04_usage.md)
