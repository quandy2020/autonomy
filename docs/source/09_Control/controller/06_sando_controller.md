# SANDO 控制器

动态环境下的局部规划：热度加权 A* 给出几何路径，时空多面体走廊把未知与动态障碍收成半平面，
三次 Bézier 最小急动度规划在走廊里选出一段多项式。在线形式是滚动时域，提交过的前缀保留。
实现位于 `control/controller/sando_controller/`，算法来源见该目录的 `README.md`。

![八个阶段与各自的源文件](../images/fig_sando_pipeline.png)

左边八行是每拍固定要走的顺序，每个阶段对应目录里的一个 `.cpp`；右上四个量决定这一拍有没有解，
右下是 `motion_model` 的真实取值表——只认四个字符串，写别的会静默回落成差速。


## 问题与适用场景

静态地图上的局部规划只需要避开已知障碍。一旦环境里有移动体，规划必须考虑「障碍下一刻在哪」。
把动态障碍当成静止的不行，把它们的速度写进硬约束又会因为预测误差导致频繁失败。SANDO 用
最坏可达集：按障碍速度把它的可达范围扩成一个凸多面体，规划只要保证不进入这个集合，就不必
精确预测轨迹。

| 场景 | 结论 | 理由 |
|---|---|---|
| 有移动障碍的室内通道 | 首选 | 速度信息参与约束，不是事后避让 |
| 四足、人形等全向移动底盘 | 适合 | `motion_model` 填 `quadruped` / `humanoid` / `wheeled_leg` 即切全向 |
| 极低算力平台 | 不适合 | 每个周期含 A* 搜索与二次规划 |
| 只有静态地图、无速度观测 | 一般 | 退化为普通走廊规划，收益有限 |
| 需要保证无碰撞证明 | 谨慎 | 最坏可达集依赖速度估计的准确性 |

## 数学原理

一次规划按下面的顺序推进，每一步只使用上一步已经得到的结果。

1. 地图上的运动体收成带速度的盒子。
2. 热度把几何路径从危险格推开，起点仍可走。
3. 路径按时间切成层，每层的自由空间收成一个凸多面体。
4. 每一层用一条三次曲线填充，急动度是常数。
5. 曲线改写成 Bézier 控制点，约束从无穷多个点变成有限个点。
6. 二进制变量决定这段曲线进入该层的哪一块多面体，并压低急动度。
7. 段时长先取下界，再在因子窗口里放大到可行。
8. 只执行已提交的前缀，其余留给下一次重规划。

急动度定义在三阶导上：

$$
j(t)=\frac{d^{3}p}{dt^{3}},\qquad
\min\ \int_{0}^{T}\lVert j(t)\rVert^{2}\,dt
+\sum_{s}\lambda_s\,\text{jerk}_{s}
$$

约束是走廊的半平面形式，对每层 $k$ 的每个面 $\pi$：

$$
A_{\pi}^{\mathsf T}p_k\le b_{\pi},\qquad k\in\text{segment}(\pi)
$$

三次曲线在对数域里求段时长：`factor_initial: 1.0` 到 `factor_final: 2.5` 之间按
`factor_step: 0.1` 放大，直到走廊可行。这一步把「时间分配」从连续优化里拆出来，避免
时段变量带来的强非线性。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[局部代价地图 + 动态障碍] --> B[连通域聚类与速度估计]
  B --> C[热加权 A*：astar_heat]
  C --> D[按时间切层]
  D --> E[每层收成凸多面体]
  E --> F[三次 Bézier + 二进制分配]
  F --> G[MIQP：最小急动度]
  G --> H[提交前缀]
  H --> I[Twist 输出]
  I --> A

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,D,E,F,G,H process
  class A,I data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 数据流与接口

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `sando_controller` |
| 输入 | 局部代价地图 | 静态障碍与自由空间 |
| 输入 | 位姿、机体系速度 | 滚动时域的初值 |
| 输入 | 外部动态障碍（可选） | 带速度的盒子，缺省时由代价地图差分估计 |
| 输出 | `/cmd_vel` | `TwistStamped`，机体系 |

| 字段 | 方向 | 含义 |
|---|---|---|
| `path` | 请求 | 参考路径，用于生成目标点 |
| `distance_to_goal` | 反馈 | 到终点距离 |
| `speed` | 反馈 | 当前线速度 |

## 参数

参数定义在 `control/proto/sando_controller.proto`，默认值取自 `sando_defaults.cpp`。
凡是在 proto 里留空或取 0 的字段，都会在初始化时被填成下表的值。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `motion_model` | string，`diff_drive` | 只认四个字符串：`quadruped`、`humanoid`、`wheeled_leg`（或 `wheel_leg`）；其余按差速 | 写 `holonomic` 这类不存在的名字不报错，会静默按差速处理 |
| `horizon` | double，8.0 | 滚动时域长度，米 | 过短看不到障碍，过长预测失真 |
| `max_linear_vel` | double，0.8 | 线速度上限 | 超过底盘能力时可行解不存在 |
| `max_lateral_vel` | double，0.5 | 横向速度上限（全向底盘） | 差速底盘下无效 |
| `max_angular_vel` | double，1.0 | 角速度上限 | 过大时转向突变 |
| `max_linear_accel` | double，1.5 | 线加速度上限 | 与底盘不符时轨迹不可执行 |
| `j_max` | double，5.0 | 急动度上限 | 过小导致走廊内无解，频繁回退到上一条轨迹 |
| `num_segments` | int，4 | 时段数 | 过少无法拐弯，过多增加求解规模 |
| `num_polytopes` | int，3 | 每层的多面体块数 | 过多增加二进制变量，求解变慢 |
| `robot_radius` | double，0.22 | 机器人半径 | 小于实际尺寸时走廊过窄仍判可行 |
| `inflation` | double，0.25 | 额外膨胀 | 过大在窄道里无解 |
| `global_planner` | string，`astar_heat` | 几何路径来源：astar_heat / sastar / sjps | sjps 遇到动态热区会回退到 astar_heat |
| `heat_weight` | double，10.0 | 热度权重 | 过大会绕远避开所有动态障碍 |
| `jerk_weight` | double，10.0 | 平滑项权重 | 过大会贴着走廊边界走 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `goal_dist_tol` | double，0.25 | 终点距离容差 | 过大提前结束，过小到不了 |
| `goal_yaw_tol` | double，0.25 | 终点航向容差 | 同上 |
| `traj_lifetime` | double，2.0 | 已提交轨迹的保留时长，秒 | 过短会频繁重规划 |
| `prediction_horizon` | double，1.0 | 动态障碍预测时域，秒 | 过短来不及避让横穿障碍 |
| `obst_max_vel` | double，0.8 | 动态障碍速度估计上限 | 过小会低估快速障碍的可达范围 |
| `hover_d_trigger` | double，1.5 | 触发悬停规避的距离 | 过小来不及停 |
| `max_expansions` | int，80000 | A* 最大扩展数 | 过小在大图上直接失败 |
| `alpha_filter_dyaw` | double，0.8 | 航向变化的一阶滤波系数 | 过小转向迟滞，过大抖动 |

## 使用指南

```bash
autolink action send_goal /follow_path \\
  '{"controller_id": "sando_controller"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

SANDO 的失败通常表现为「一直走上一条轨迹」，排查顺序是先看优化是否可行，再看走廊是否过窄：

```bash
autolink channel hz /cmd_vel
autolink node info controller_server
```

改完 `motion_model` 先看启动日志确认真的生效：

```text
Configured SANDO ground controller: <id> model=<你的值>
```

写了 `holonomic` 却看到 `model=diff_drive`，就是回落了——这类错误不会报错，只会让横向速度
永远为零。

如果日志里持续出现重规划失败，先把 `j_max` 放宽到 8.0、`inflation` 降到 0.2，确认走廊存在
再逐步收紧。四足机器人把 `motion_model` 改成 `quadruped`，此时横向速度生效。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 每个周期都重规划 | 走廊不可行或超时 | 放宽 `j_max`，减少 `num_segments` |
| 轨迹绕很远 | `heat_weight` 过大 | 降到 5.0 |
| 障碍横穿时来不及停 | `prediction_horizon` 过短 | 提高到 1.5 秒 |
| 差速底盘出现横移 | `motion_model` 填错 | 改回 `diff_drive` |
| 原地不动并输出悬停 | `hover_d_trigger` 触发后未解除 | 检查障碍是否已离开可达集 |

## 小结

SANDO 把动态障碍的不确定性换成最坏可达集：只要规划不进入这个集合，就不依赖精确预测。
代价是每周期要跑 A* 与 MIQP，走廊不可行时会回退到上一条轨迹。它是动态室内场景中较完整的
方案，但对算力要求高。

## 延伸阅读

- 约束型 MPC：[NMPC 控制器](04_nmpc_controller.md)
- 采样型 MPC：[MPPI 控制器](02_mppi_controller.md)
- 执行侧安全校验：[SanD 执行安全](08_sand_execution_safety.md)
