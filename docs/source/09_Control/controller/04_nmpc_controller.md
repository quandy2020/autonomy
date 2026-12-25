# NMPC 控制器

非线性模型预测控制：把动力学与约束写成优化问题，在线求解后只执行第一段。它能显式表达速度
与加速度边界，代价是求解时间与初值敏感性。实现位于 `control/controller/nmpc_controller/`，
默认求解器是 DDP。

## 问题与适用场景

几何法把约束放在事后：先算出期望速度，再截断到上限。截断后的指令不再是原来的几何解，
跟踪误差因此累积。NMPC 把约束放进优化问题，解出来的控制量天然满足边界。差别在急弯与
加减速频繁的场景最明显。

| 场景 | 结论 | 理由 |
|---|---|---|
| 需要显式速度、加速度约束 | 首选 | 约束写在可行域里，不是事后截断 |
| 高动态、频繁转向 | 适合 | 预测时域内可提前减速 |
| 极低算力平台 | 不适合 | 单拍求解开销远高于几何法 |
| 障碍密集且不规则 | 谨慎 | 初值差时不收敛，需要回退策略 |
| 需要确定性时延 | 不适合 | 求解时间随场景波动 |

## 数学原理

设状态 $x_k=(x,y,\theta)$、控制 $u_k=(v,\omega)$，离散动力学 $x_{k+1}=f(x_k,u_k)$，则每拍求解：

$$
\min_{u_{0:H-1}}\ \sum_{k=0}^{H-1}\Bigl[
w_p\,\lVert p_k-p_k^{\text{ref}}\rVert^2+w_\theta\,(\theta_k-\theta_k^{\text{ref}})^2
+w_v\,v_k^2+w_\omega\,\omega_k^2\Bigr]
+w_p^{T}\lVert p_H-p_H^{\text{ref}}\rVert^2+w_\theta^{T}(\theta_H-\theta_H^{\text{ref}})^2
$$

约束为

$$
s.t.\quad x_{k+1}=f(x_k,u_k),\qquad v_{\min}\le v_k\le v_{\max},\qquad |\omega_k|\le\omega_{\max}
$$

权重对应 `weight_pos`（10）、`weight_yaw`（5）、`weight_linear`（0.1）、`weight_angular`（0.05），
终端项对应 `weight_terminal_pos`（50）与 `weight_terminal_yaw`（20）。终端权重远大于过程
权重，作用是让时域末端的偏差也被压住，否则求解器会把误差推到最后一刻。

![NMPC 的滚动时域](../images/fig_nmpc_horizon.png)

粉线是 40 步最优控制序列，黑色加粗段是这一步真正下发的前缀。`horizon_steps: 40` 与
`model_dt: 0.05` 相乘得到 2 秒预测时域；只执行首段，下一拍用新状态重新求解，这就是滚动
时域。

求解器通过 `solver_type` 选择：`ddp` 为默认的微分动态规划，`fmpc` 预留用于不等式约束。
C/GMRES 相关参数 `cgmres_horizon_divisions: 25` 与 `cgmres_k_max: 5` 控制时域离散数与
Krylov 子空间维数，`max_solver_iter: 30` 是单拍迭代上限。三者共同决定单拍耗时。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  FP["/follow_path"] --> PP["路径投影 path_search_window 2.0 m"]
  PP --> OCP["构造 OCP 40 步"]
  POSE["定位位姿 + 局部代价地图"] --> OCP
  OCP --> DDP["DDP 迭代最多 30 次"]
  DDP --> OPT["最优序列"]
  OPT --> FIRST["取首段"]
  FIRST --> CHK["碰撞校验"]
  CHK --> CV["/cmd_vel"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class OCP,DDP,OPT,FIRST,CHK process
  class FP,PP,POSE,CV data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `nmpc_controller` |
| 输入 | `/plan` | 参考路径，投影后作为跟踪目标 |
| 输入 | 局部代价地图 | 碰撞检测与代价项 |
| 输出 | `/cmd_vel` | `TwistStamped` |
| 反馈 | `distance_to_goal` | 到终点距离 |

## 参数

参数定义在 `control/proto/nmpc_controller.proto`，默认值取自
`control/controller/nmpc_controller/parameter_defaults.cpp`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `horizon_steps` | int，40 | 预测步数 | 时域等于 `horizon_steps × model_dt`；缩短后看不到远处约束 |
| `model_dt` | double，0.05 | 单步时长，秒 | 必须与控制周期一致，否则预测与实际错位 |
| `max_solver_iter` | int，30 | 单拍最大迭代次数 | 过大挤压实时预算；过小解质量差、跟踪发散 |
| `solver_type` | string，`ddp` | 求解器选择 | 填错名称时回退到默认求解器 |
| `max_linear_vel` | double，0.5 | 线速度上限（硬约束） | 超过底盘能力时约束失效 |
| `min_linear_vel` | double，-0.2 | 倒车速度下限 | 设为 0 则禁止倒车；过宽则倒车过快 |
| `max_angular_vel` | double，1.5 | 角速度上限 | 过大时转向指令被底盘截断 |
| `lookahead_dist` | double，0.6 | 路径前视距离 | 过小抖动、过大切角 |
| `weight_pos` | double，10.0 | 位置误差权重 | 过小时贴着参考线走不动，过大时抖动 |
| `weight_yaw` | double，5.0 | 航向误差权重 | 过小时到点朝向对不上 |
| `weight_terminal_pos` | double，50.0 | 终端位置权重 | 过小则误差被推到末端，表现为到点不稳 |
| `weight_terminal_yaw` | double，20.0 | 终端航向权重 | 同上 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `weight_linear` | double，0.1 | 线速度惩罚 | 过大会不肯加速，反应迟钝 |
| `weight_angular` | double，0.05 | 角速度惩罚 | 过大会转向迟缓，弯道跟不上 |
| `path_search_window` | double，2.0 | 路径投影的搜索窗口，米 | 过小在定位跳变时找不到投影点 |
| `prune_distance` | double，1.5 | 路径剪枝距离 | 过大会剪掉弯道 |
| `approach_velocity_scaling_dist` | double，0.8 | 终点前降速距离 | 过小急停，过大最后一段太慢 |
| `min_approach_linear_vel` | double，0.05 | 终点前最低速度 | 过大冲过终点 |
| `collision_cost_threshold` | double，253.0 | 判定碰撞的代价值 | 调到 200 以下会把膨胀区也当障碍 |
| `max_plan_search_dist` | double，5.0 | 搜索投影点的最大距离 | 过小时路径切换瞬间失败 |

## 使用指南

```bash
autolink action send_goal /follow_path \\
  '{"controller_id": "nmpc_controller"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

NMPC 的调参分两段：先让求解在预算内完成，再调跟踪质量。

```text
第一段：horizon_steps / max_solver_iter / cgmres_horizon_divisions
        目标是单拍稳定低于 50 ms
第二段：weight_pos / weight_yaw / 终端权重
        目标是稳态误差小、到点姿态准
```

判断求解是否吃满预算，看 `/cmd_vel` 的实际频率：

```bash
autolink channel hz /cmd_vel      # 应稳定在 20 Hz
autolink param get controller_server controller_frequency
```

频率掉到 12 Hz 以下说明单拍求解超过了控制周期，此时优先降 `max_solver_iter`，再考虑降
`horizon_steps`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 偶发不收敛、输出跳变 | 初值差或约束冲突 | 提高 `max_solver_iter`，检查速度上下限是否自相矛盾 |
| 单拍超时、频率下降 | 步数或迭代过多 | 降 `horizon_steps` 到 30，或降 `max_solver_iter` 到 20 |
| 车辆不跟随路径 | 权重偏向平滑 | 提高 `weight_pos` 到 20 |
| 到点朝向对不上 | 终端航向权重低 | 提高 `weight_terminal_yaw` |
| 倒车过多 | 倒车下限过宽 | 收紧 `min_linear_vel` |
| 弯道处切角 | `lookahead_dist` 过大 | 降到 0.4 |

## 小结

NMPC 的价值是「约束即代码」：速度与加速度边界写进优化问题，解本身就满足。代价是求解时间
与初值敏感。参数调整本质是在实时性与解质量之间分配预算，先保证频率，再谈跟踪。

## 延伸阅读

- 采样型对比：[MPPI 控制器](02_mppi_controller.md)
- 几何跟踪：[Graceful 控制器](01_graceful_controller.md)
- 学习型控制：[Policy 控制器](07_policy_controller.md)
