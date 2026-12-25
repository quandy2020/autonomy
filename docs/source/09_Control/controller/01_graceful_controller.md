# Graceful 控制器

几何跟踪型控制器：按前视点与当前位姿算出所需曲率，再转成线速度与角速度。没有优化求解，
也没有采样，每拍计算量固定且很小，适合算力受限的板端。它同时是仓库里的默认遥操与
导航控制器。

## 问题与适用场景

路径跟踪要解决两个问题：横向偏差收敛，以及转弯时不超调。纯跟踪把这两个问题合成一个几何
关系——前视点决定圆弧，圆弧决定角速度。但固定速度下走急弯必然冲出去，所以还需要一条速度
随曲率下降的规律。Graceful 把两者分开写：曲率律管方向，速度律管快慢。

| 场景 | 结论 | 理由 |
|---|---|---|
| 板端单核、低算力平台 | 首选 | 每拍只有三角函数与四则运算 |
| 平顺长路径、低速巡检 | 适合 | 前视点保证平滑，减速律抑制超调 |
| 密集动态障碍 | 不适合 | 无预测、无避障，只做路径跟踪 |
| 需要速度约束证明 | 不适合 | 约束是经验律，不是显式可行域 |
| 倒车、狭缝调头 | 受限 | `allow_backward` 默认关闭，调头依赖原地旋转 |

## 数学原理

设目标点在机器人坐标系下的极坐标为 $(r,\phi,\delta)$，三个量的含义是：$r$ 为距离，$\phi$
为目标朝向相对视线的偏角，$\delta$ 为机器人航向相对视线的偏角。曲率由 Park–Kuipers 型
控制律给出，源码在 `control/controller/graceful_controller/smooth_control_law.cpp`：

$$
\kappa=-\frac{1}{r}\left[k_\delta\bigl(\delta-\arctan(-k_\phi\phi)\bigr)
+\left(1+\frac{k_\phi}{1+(k_\phi\phi)^2}\right)\sin\delta\right]
$$

方括号里有两项：第一项 $k_\delta(\delta-\arctan(-k_\phi\phi))$ 是转向误差的反馈，第二项
是前馈，随 $\phi$ 增大而增大，用来抵消目标在侧方时的额外转向需求。$k_\phi$ 越大，前馈越
积极；$k_\delta$ 越大，反馈越硬。

曲率确定后，速度按三段递减取最小值：

$$
v=\min\left(\frac{v_{\max}}{1+\beta|\kappa|^\lambda},\;
\frac{v_{\max}\,r}{r_{\text{slow}}},\;
\sqrt{2\,r\,a_{\max}}\right)
$$

第一项按曲率降速，第二项在减速半径内线性收敛，第三项是按最大减速度反推的可停速度。三者
取最小后，再夹到 $[v_{\min},v_{\max}]$。角速度由 $\omega=\kappa v$ 得到，超过
$\omega_{\max}$ 时按比例回退线速度：$v=\omega_{\max}/|\kappa|$。

![曲率与线速度的关系](../images/fig_graceful_speed.png)

三条曲线是同一个公式在 $\beta$ 取 0.2、0.4、0.8 时的形状。默认 0.4 在 $|\kappa|=1$（转弯
半径 1 米）时保留约 71% 的速度，在 $|\kappa|=2$ 时降到约 38%。$\beta$ 调到 0.8 会让急弯处
速度掉到 33% 以下，表现为「到弯道就停」。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  FP["/follow_path 路径"] --> PR["路径剪枝 prune_distance"]
  PR --> LA["选取前视点 min/max_lookahead"]
  POSE["定位位姿 + 局部代价地图"] --> LA
  LA --> CUR["曲率律"]
  CUR --> SPD["速度律"]
  SPD --> LIM["限幅"]
  LIM --> CV["/cmd_vel"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class CUR,SPD,LIM process
  class FP,PR,LA,POSE,CV data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | 主入口，`controller_id` 填 `graceful_controller` |
| action | `/spin` | 原地转到指定角度 |
| action | `/backup` | 沿反方向后退指定距离 |
| action | `/wait` | 保持静止指定时长 |
| 输出 | `/cmd_vel` | `TwistStamped`，被命令门控与底盘共享 |

请求与反馈字段：

| 字段 | 方向 | 含义 |
|---|---|---|
| `path` | 请求 | 待跟踪路径，通常来自 `/plan` |
| `controller_id` | 请求 | 选控制器；留空用 `default_controller_id` |
| `goal_checker_id` | 请求 | 到点判定器；默认 `SimpleGoalChecker` |
| `progress_checker_id` | 请求 | 卡死判定器；默认 `SimpleProgressChecker` |
| `distance_to_goal` | 反馈 | 到终点距离，用于上层显示进度 |
| `speed` | 反馈 | 当前线速度 |

控制频率由 `controller_frequency: 20` 决定，即每 50 ms 一拍。`failure_tolerance: 30`
表示连续 30 拍拿不到有效指令才判定失败，对应 1.5 秒的容忍窗口。

## 参数

参数定义在 `control/proto/graceful_controller.proto`，默认值取自
`control/conf/controller.pb.txt` 的 `graceful_controller_options` 段。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `k_phi` | double，2.0 | 前馈增益，越大越积极转向 | 过大时接近目标会画龙；过小时侧向偏差收敛慢 |
| `k_delta` | double，1.0 | 反馈增益，越大越硬 | 过大在窄通道里振荡；过小则转弯迟滞 |
| `beta` | double，0.4 | 曲率降速强度 | 调大后弯道速度骤降，表现为走走停停；调小则急弯超调 |
| `lambda` | double，2.0 | 降速曲线的陡度 | 大于 2 时只有急弯才减速，缓弯几乎不降速 |
| `slowdown_radius` | double，1.5 | 进入该半径开始线性减速，单位米 | 过小时在终点前冲过再倒回；过大则最后 1.5 m 走得很慢 |
| `deceleration_max` | double，2.5 | 可停速度反推用的减速度 | 填大于实际能力时终点前刹不住 |
| `v_linear_max` | double，0.5 | 线速度上限 | 超过底盘实际能力会导致跟踪误差累积 |
| `v_linear_min` | double，0.1 | 线速度下限 | 过大会在终点附近过冲；过小会让底盘进入死区 |
| `v_angular_max` | double，1.0 | 角速度上限 | 大于底盘能力时转向不到位 |
| `max_lookahead` | double，1.0 | 前视距离上限 | 过大会切角、贴内侧障碍 |
| `min_lookahead` | double，0.25 | 前视距离下限 | 过小会让转向指令抖动 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `initial_rotation` | bool，true | 起步先转到朝向目标再前进 | 关闭后起步会画弧，窄处容易蹭墙 |
| `initial_rotation_tolerance` | double，0.75 | 初始旋转的角度容差，单位弧度 | 调大后没对准就前进；调小则在误差边界反复转 |
| `prefer_final_rotation` | bool，true | 到点前先转到终点朝向 | 关闭后终点姿态靠路径保证，可能对不上 |
| `rotation_scaling_factor` | double，0.5 | 旋转速度缩放 | 过小转向拖沓；过大则原地旋转时抖动 |
| `allow_backward` | bool，false | 是否允许沿路径反向行驶 | 打开前必须确认底盘与避障支持倒车 |
| `use_collision_detection` | bool，false | 是否在旋转时做碰撞检测 | 打开的代价是每拍多一次足迹检查 |
| `max_robot_pose_search_dist` | double，8.0 | 在路径上搜索最近点的最远距离 | 过小时定位跳变会导致找不到投影点 |
| `transform_tolerance` | double，0.1 | 变换查询容忍时间，单位秒 | 过小在 TF 抖动时整拍失败 |

## 使用指南

直接跟踪一条路径：

```bash
autolink action send_goal /follow_path \\
  '{"controller_id": "graceful_controller"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

实际使用中路径由上游填入。跑完整链路时先发规划请求，再把结果转给控制：

```bash
autolink channel hz /plan          # 规划是否在 5 Hz 输出
autolink channel hz /cmd_vel       # 控制是否在 20 Hz 输出
autolink param get controller_server controller_frequency
```

调参按「前视 → 速度 → 增益」的顺序，反过来会互相掩盖：

```text
1. max_lookahead / min_lookahead 先对齐机器人尺寸与速度
2. beta 决定弯道降多少速，用实车过弯观察
3. k_phi / k_delta 最后动，每次只改一个
```

在窄通道里把 `prefer_final_rotation` 打开会带来明显收益：终点前先转再走，横向误差不再
累积到最后一刻。而在开阔场地关掉它可以让轨迹更连续。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 终点附近来回修正 | `slowdown_radius` 小于刹停距离 | 增大到 2.0 m，或降低 `v_linear_max` |
| 转弯处冲出路径 | `beta` 过小或 `v_linear_max` 过高 | 提高 `beta` 到 0.5，或降速 |
| 直线段左右画龙 | `k_phi` 过大 | 降到 1.5 试 |
| 起步画弧、蹭墙 | `initial_rotation` 关闭 | 打开它，并检查 `initial_rotation_tolerance` |
| 整拍不出指令 | TF 超时 | 提高 `transform_tolerance` 到 0.2 |
| 到点不判定成功 | 终点朝向误差超过 `yaw_goal_tolerance` | 打开 `prefer_final_rotation`，或放宽检查器阈值 |

## 小结

Graceful 把跟踪拆成两件事：曲率律决定往哪走，速度律决定走多快。$k_\phi$、$k_\delta$ 调
方向，$\beta$、$\lambda$ 调速度，前视距离与旋转开关调形态。它用可预测性换掉了优化能力，
是低算力平台与遥操场景的默认选择。

## 延伸阅读

- 采样型控制器：[MPPI 控制器](02_mppi_controller.md)
- 受约束的纯跟踪：[RPP 控制器](03_rpp_controller.md)
- 到点与卡死判定：[检查器](../02_checkers.md)
- 速度平滑：[速度平滑器](../03_velocity_smoother.md)
