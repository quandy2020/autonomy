# NeuPAN 控制器

学习增强的模型预测控制：用一个小网络把激光点云编码成「点到机器人的距离矩阵」，再把这个
矩阵当作线性约束交给凸优化求解。网络负责感知几何，优化负责满足运动学。实现位于
`control/controller/neupan_controller/`。

![一拍内的五步与示例配置](../images/fig_neupan_loop.png)

左边五步每拍全走一遍：点云截断、编码距离、线性化、凸优化、输出。右侧十个量来自
`conf/neupan_controller_example.pb.txt`；注意它是示例，不是默认值——`controller.pb.txt` 里
neupan 那一行是注释掉的，需要自己加一行 `controller_plugins` 才会加载。

## 问题与适用场景

点云障碍物数量不定，直接写进优化问题会让规模随观测变化，求解时间不可控。NeuPAN 的做法是
先把「机器人到每个障碍点的距离」用网络一次算出，把 $N$ 个点的约束压成一组与机器人位姿线性
相关的下界。求解器看到的规模因此固定。

| 场景 | 结论 | 理由 |
|---|---|---|
| 窄道、贴边通行 | 首选 | 距离约束显式，能贴着障碍走 |
| 激光雷达为主要感知 | 适合 | 输入是二维点，编码器对点数不敏感 |
| 无训练产物、只做快速验证 | 不适合 | 缺少 ONNX 权重时无法初始化 |
| 极低算力平台 | 谨慎 | 每拍含一次网络推理 |
| 视野内障碍极多（数百点） | 谨慎 | 约束点数受 `max_obstacle_points_for_constraints` 限制 |

## 数学原理

记机器人状态 $p_k=(x_k,y_k,\theta_k)$，参考路径上的目标 $p_k^{\text{ref}}$，控制 $u_k=(v_k,\omega_k)$。
每个控制周期求解：

$$
\min_{u_{0:H-1}}\ \sum_{k=0}^{H-1}\Bigl[
w_s\lVert p_k-p_k^{\text{ref}}\rVert^2+w_u\lVert u_k\rVert^2\Bigr]
\quad\text{s.t.}\quad p_{k+1}=f(p_k,u_k),\ \ d\bigl(p_k,\mathcal O\bigr)\ge d_{\min}
$$

$d(p_k,\mathcal O)$ 是机器人到障碍集合的最小距离。难点在它关于 $p_k$ 非凸。NeuPAN 用网络
在给定点云下输出一个距离矩阵 $D$，把每个障碍点 $o_i$ 的约束线性化为

$$
n_i^{\mathsf T}p_k\ \ge\ b_i,\qquad n_i=\nabla_{p}D\bigl(p_k,o_i\bigr)
$$

即用当前位姿处的一阶近似替代真实距离，迭代求解时更新线性化点。这就是它被称为「神经」
MPC 的原因：网络不输出控制量，只输出约束的几何系数。

网络部分是距离编码器，输入形状 $[N,2]$ 的点坐标，输出 $[N,\text{edge\_count}]$ 的距离特征。
权重用 `autonomy/control/controller/neupan_controller/tools/export_distance_encoder_onnx.py`
从训练产物导出：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[激光点云 /scan] --> B[筛选最近 N 个点]
  B --> C[distance encoder ONNX]
  C --> D[距离矩阵 D]
  D --> E[线性化约束]
  F[参考路径] --> G[NRMP 凸优化]
  E --> G
  G --> H[Twist]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D,E,G,H process
  class A,F data
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 数据流与接口

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `neupan_controller` |
| 输入 | `/scan` | 二维激光，点在机体系下 |
| 输入 | `/plan` | 参考路径 |
| 输出 | `/cmd_vel` | `TwistStamped` |
| 模型 | ONNX / TensorRT | 由 `inference_backend` 选择 |

| 字段 | 方向 | 含义 |
|---|---|---|
| `path` | 请求 | 参考路径 |
| `distance_to_goal` | 反馈 | 到终点距离 |
| `speed` | 反馈 | 当前线速度 |

## 参数

参数定义在 `control/proto/neupan_controller.proto`，默认值取自
`controller.cpp` 的初始化逻辑（`planning_horizon` 等为 0 时取内置默认）。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `planning_horizon` | int，10 | 预测步数 | 步数不足时看不到远处约束；步数过多求解变慢 |
| `control_period` | double，0.1 | 控制周期，秒 | 必须与实际下发频率一致 |
| `reference_linear_speed` | double，0.5 | 路径跟踪的标称线速度 | 过大时贴边通行会失稳 |
| `collision_stop_distance` | double，0.1 | 距离低于该值立即停车 | 设为 0 会失去最后一道保护 |
| `max_linear_speed` | double，1.0 | 线速度上限 | 超过底盘能力时指令被截断 |
| `max_angular_speed` | double，1.0 | 角速度上限 | 同上 |
| `robot_kinematics` | string，`differential` | 运动学模型：differential / omni / ackermann | 与底盘不符时可行域错误 |
| `neural_encoder_model_path` | string，空 | 距离编码器 ONNX 路径 | 路径错时初始化失败，控制器不可用 |
| `inference_backend` | string，`onnx` | 推理后端：onnx / tensorrt | TensorRT 需匹配的 GPU 与版本 |
| `max_obstacle_points_for_encoder` | int | 送入编码器的点数上限 | 过小会丢失近处障碍 |
| `max_obstacle_points_for_constraints` | int | 参与约束的点数上限 | 过小则约束不完备 |
| `goal_position_tolerance` | double | 终点位置容差 | 过大提前停，过小到不了 |
| `goal_yaw_tolerance` | double | 终点航向容差 | 同上 |

`footprint_vertices` 可以直接给凸多边形足迹；留空时由 `footprint_length`、`footprint_width`、
`wheelbase` 生成轴对齐矩形。`laser_scan_pose_in_base` 是激光在机体系下的位姿 $[x,y,\text{yaw}]$，
填错会让所有约束偏移同样的量。

## 使用指南

先在 `controller.pb.txt` 里打开插件（默认被注释掉），再确认权重文件存在：

```text
# autonomy/control/conf/controller.pb.txt
controller_plugins: "neupan_controller:NeupanController"

neupan_controller_options {
  neural_encoder_model_path: "models/neupan_distance_encoder.onnx"
  inference_backend: "onnx"
}
```

`neural_encoder_model_path` 为相对路径时按 `autonomy/control/conf/` 解析。启动后先确认模型加载成功：

```bash
autolink node info controller_server
autolink channel hz /cmd_vel
```

排查贴边失稳时按顺序看三处：`laser_scan_pose_in_base` 是否与实际安装一致；
`collision_stop_distance` 是否被触发；`max_obstacle_points_for_constraints` 是否把近处点筛掉了。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 控制器启动即报错 | 权重路径错或 ONNX 版本不兼容 | 用绝对路径确认文件存在，重导出 ONNX |
| 一有障碍就急停 | `collision_stop_distance` 过大 | 降到 0.05 |
| 贴边时轨迹抖动 | 线性化点更新过频 | 降低 `planner_iteration_count` |
| 转弯半径不符合底盘 | `robot_kinematics` 与实际不符 | 改成 `ackermann` 并填 `wheelbase` |
| 近处障碍被忽略 | 点数上限过小 | 提高 `max_obstacle_points_for_constraints` |

## 小结

NeuPAN 把感知和优化分开：网络输出约束系数，凸优化输出控制。这样点云规模不再直接影响求解
时间，代价是依赖训练产物与推理后端。它是窄道贴边场景里少数能显式表达距离约束的方案。

## 延伸阅读

- 约束优化的经典做法：[NMPC 控制器](04_nmpc_controller.md)
- 采样型对抗复杂约束：[MPPI 控制器](02_mppi_controller.md)
- 学习型策略：[Policy 控制器](07_policy_controller.md)
