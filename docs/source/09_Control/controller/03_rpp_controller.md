# RPP 控制器

RPP 是受约束的纯跟踪（regulated pure pursuit）：用前视点确定目标点，算出圆弧曲率，再对曲率
与速度做两层约束后输出。决策是几何的，约束是显式的，介于几何法与优化法之间。实现位于
`control/controller/pure_pursuit_controller/`，参数与 Nav2 的同名控制器对齐。

## 问题与适用场景

纯跟踪有两个典型毛病：前视点落在路径外侧时切角、撞内侧障碍；速度固定时过弯冲出去。两者的
根源相同——几何法只保证「朝前视点走」，不保证走得安全。RPP 在两处补上约束：弯太急就减速，
离障碍太近就减速。

| 场景 | 结论 | 理由 |
|---|---|---|
| 平滑路径、中低速跟踪 | 首选 | 几何法足够，约束补齐安全性 |
| 算力紧张的平台 | 适合 | 无采样无求解，单拍只有插值与查表 |
| 密集障碍、需要绕行 | 不适合 | 只跟踪不规划，没有局部避障能力 |
| 高速（大于 1 m/s） | 谨慎 | 前视距离需随速度放大，否则切角 |
| 需要倒车跟踪 | 受限 | `allow_reversing` 默认关闭 |

## 数学原理

前视点 $P=(x,y)$ 在车体坐标系下给出，圆弧曲率由弦长关系直接得到：

$$
\kappa=\frac{2y}{x^2+y^2}=\frac{2\sin\alpha}{L}
$$

其中 $L=\sqrt{x^2+y^2}$ 是前视距离，$\alpha$ 是前视点相对车头方向的夹角。源码在
`controller.cpp` 的 `calculateCurvature`，当 $x^2+y^2$ 小于 $10^{-3}$ 时直接返回 0，避免
近距离时数值爆炸。

![纯跟踪的前视几何：蓝点是车、粉点是前视点、虚线圆是前视半径](../images/fig_pure_pursuit.png)

图上虚线是参考路径，蓝点是机器人，粉点是前视点，虚线圆是前视半径。前视距离变小，粉点靠近
车头，曲率变化剧烈；前视距离变大，粉点远离，轨迹更平顺但更容易切角。

曲率确定后，速度先取 `desired_linear_vel`，再过两道约束。第一道是曲率约束，转弯半径小于
`regulated_linear_scaling_min_radius` 时线性降速：

$$
v\leftarrow v\left(1-\frac{|R_{\min}-R|}{R_{\min}}\right),\qquad R=\frac{1}{|\kappa|}
$$

第二道是代价约束。膨胀层写代价的方式是：$d>r$ 时 $c=252e^{-f(d-r)}$，内切半径以内写 253，
命中障碍写 254。控制器把这个代价反解回距离：

$$
d=\frac{f\,r-\ln c+\ln 253}{f}
$$

$f$ 是 `inflation_cost_scaling_factor`，$r$ 是内切半径，$c$ 是当前位置代价值。代价值被截断成整数，
反解出的距离因此略偏大；$c$ 接近 253 时偏差可以忽略。$c$ 为 0 或 255 时，这条约束整段跳过。

距离小于 `cost_scaling_dist` 时，速度乘一个线性因子：

$$
v\leftarrow v\cdot g\cdot\frac{d}{d_{\text{scale}}}
$$

$g$ 是 `cost_scaling_gain`，缺省 1.0，此时因子正好等于 $d/d_{\text{scale}}$。源码里没有指数项，
写成幂律会高估减速强度。因子只在 $d<d_{\text{scale}}$ 内生效，所以 $g\ne1$ 会在边界处跳变。

![三条曲线：g 等于 1 在边界处连续，小于 1 突降，大于 1 在带内超过原速](../images/fig_rpp_cost_law.png)

读这张图看两点：斜线的斜率是 $g/d_{\text{scale}}$；$d=d_{\text{scale}}$ 处只有 $g=1$ 连续。
把 $g$ 调到 1 以上，等于让机器人在障碍附近比开阔地跑得更快。

两道约束都作用后，速度不低于 `regulated_linear_scaling_min_speed`，再按 $v = \omega/\kappa$
换算成角速度。

此外还有三道保护：接近终点时按 `approach_velocity_scaling_dist` 降速到
`min_approach_linear_velocity`；航向偏差超过 `rotate_to_heading_min_angle` 时先原地转向；
`use_collision_detection` 打开时按 `max_allowed_time_to_collision_up_to_carrot` 向前投影
机器人足迹，遇到碰撞直接拒绝该指令。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  FP["/follow_path"] --> TF["路径变换到车体坐标系"]
  TF --> LD["前视距离：固定或按速度缩放"]
  LD --> IP["插值出前视点"]
  IP --> CUR["曲率"]
  CUR --> CC["曲率约束"]
  CC --> COST["代价约束"]
  COST --> COL["碰撞投影"]
  COL --> CV["/cmd_vel"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class LD,CUR,CC,COST,COL process
  class FP,TF,IP,CV data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `pure_pursuit_controller` |
| 输入 | `/plan` | 全局路径 |
| 输入 | 局部代价地图 | 用于代价约束与碰撞投影 |
| 输出 | `/cmd_vel` | `TwistStamped` |

| 字段 | 方向 | 含义 |
|---|---|---|
| `path` | 请求 | 待跟踪路径，需包含朝向 |
| `controller_id` | 请求 | 控制器标识 |
| `distance_to_goal` | 反馈 | 到终点距离 |
| `speed` | 反馈 | 当前线速度 |

## 参数

参数定义在 `control/proto/pure_pursuit_controller.proto`，默认值取自
`parameter_handler.cpp` 的 `DefaultOptions()`，与 Nav2 保持对齐。

第一组管「往哪走、敢不敢快拐」：前视距离与曲率上限直接决定转弯半径。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `desired_linear_vel` | double，0.5 | 约束前的基准线速度 | 超过底盘能力导致跟踪误差累积 |
| `lookahead_dist` | double，0.6 | 固定前视距离 | 过小抖动、过大切角 |
| `min_lookahead_dist` | double，0.3 | 按速度缩放时的下限 | 过小在低速时曲率突变 |
| `max_lookahead_dist` | double，0.9 | 按速度缩放时的上限 | 过大时高速切内侧障碍 |
| `use_velocity_scaled_lookahead_dist` | bool，false | 前视距离是否随速度变化 | 关闭后高速段切角明显 |
| `lookahead_time` | double，1.5 | 速度缩放系数，$L=v\cdot t$ | 与其他项配合，单独调意义不大 |
| `use_regulated_linear_velocity_scaling` | bool，true | 曲率约束开关 | 关闭后急弯不减速，冲出路径 |
| `regulated_linear_scaling_min_radius` | double，0.90 | 触发降速的转弯半径 | 过大时直线段也降速；过小时急弯来不及减 |
| `regulated_linear_scaling_min_speed` | double，0.25 | 降速下限 | 过小时弯道几乎停车 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `use_cost_regulated_linear_velocity_scaling` | bool，true | 代价约束开关，第二组从这里开始 | 关闭后贴障碍不减速，只剩曲率约束 |
| `cost_scaling_dist` | double，0.6 | 触发降速的障碍距离 | 过大会整片区域都降速，过小则来不及 |
| `cost_scaling_gain` | double，1.0 | 线性增益，因子 $=g\,d/d_{\text{scale}}$ | 大于 1 时贴近障碍反而提速；小于 1 时在 $d_{\text{scale}}$ 处突降 |
| `inflation_cost_scaling_factor` | double，3.0 | 反解距离用的膨胀系数 | 必须大于 0；关闭时该约束自动禁用 |
| `min_approach_linear_velocity` | double，0.05 | 接近终点时的最低速度 | 过大会冲过终点 |
| `approach_velocity_scaling_dist` | double，0.6 | 终点前开始降速的距离 | 过小会急停 |
| `use_rotate_to_heading` | bool，true | 航向偏差大时先原地转 | 关闭后起步画弧、窄处蹭墙 |
| `rotate_to_heading_min_angle` | double，0.785 | 触发原地转向的角度阈值，弧度 | 过小频繁原地转，过大则贴着障碍转弯 |
| `max_angular_accel` | double，3.2 | 角加速度上限 | 超过底盘能力时转向指令被截断 |

## 使用指南

```bash
autolink action send_goal /follow_path \\
  '{"controller_id": "pure_pursuit_controller"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

调参按「前视 → 速度 → 约束」的顺序，顺序反了会互相掩盖：

```text
1. lookahead_dist 按机器人尺寸与速度定，先让轨迹不抖
2. desired_linear_vel 定基准速度
3. regulated_linear_scaling_min_radius 与 cost_scaling_dist 补安全性
```

验证两个约束是否真的生效，比对开启与关闭时的过弯速度：

```bash
autolink channel hz /cmd_vel
autolink channel info /local_costmap
```

如果实车速度始终等于 `desired_linear_vel`，说明两道约束都没触发：先确认局部代价地图的
`inflation_layer` 已启用，再检查 `inflation_cost_scaling_factor` 是否为 0（为 0 时代价约束会
被自动禁用）。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 过弯冲出路径 | 曲率约束被关闭或半径阈值过大 | 打开 `use_regulated_linear_velocity_scaling`，把阈值降到 0.6 |
| 贴墙走不减速 | 代价约束未生效 | 检查 `inflation_cost_scaling_factor` 大于 0、`cost_scaling_dist` 为 0.6 |
| 直线段频繁减速 | `cost_scaling_dist` 过大 | 降到 0.4 |
| 贴近障碍反而加速 | `cost_scaling_gain` 大于 1，因子超过 1 | 取 1.0，让因子等于 $d/d_{\text{scale}}$ |
| 降速带边界抖动 | `cost_scaling_gain` 不等于 1，边界处速度跳变 | 取 1.0 |
| 终点前冲过再倒回 | `min_approach_linear_velocity` 过大 | 降到 0.05 |
| 起步画弧 | `use_rotate_to_heading` 关闭 | 打开它 |
| 窄通道里不停原地转 | `rotate_to_heading_min_angle` 过小 | 提高到 1.0 弧度 |

## 小结

RPP 的骨架是纯跟踪：前视点定曲率，曲率定角速度。区别在于两道显式约束——转弯半径太小就
减速，离障碍太近就减速——它们把几何法的安全性补了回来。调参顺序必须是前视、速度、约束。

## 延伸阅读

- 几何跟踪的完整控制律：[Graceful 控制器](01_graceful_controller.md)
- 采样型优化：[MPPI 控制器](02_mppi_controller.md)
- 局部代价地图与膨胀：[控制架构](../01_architecture.md)
