# 机械臂操作栈（automanip）

默认行为：`automanip` 起一个 MoveIt 同构的规划与执行服务，默认加载 `test_arm` 的 URDF / SRDF、
规划组 `arm`、`pilz_ptp` 规划器与 `kdl` 运动学；轨迹发到 `/arm_controller/joint_trajectory`，
动作入口是 `/automanip/move`。

本页范围：两个子包的分工、四类规划器与 MoveIt2 同构适配器链、bolza 的 OCP 求解器、参数与示例运行。机械臂
消息字段见[机械臂消息](../14_Commsgs/fields/manipulation.md)，底盘控制见[控制器总览](04_controller_algorithms.md)。

![目标经场景与规划器变成几何路径，适配器链补时间律；下方两栏是规划器族与 bolza 的分工](images/fig_manip_pipeline.png)

## 两个子包

| 子包 | 路径 | 职责 |
|---|---|---|
| 规划执行栈 | `automanip/` | 模型、规划、流水线、执行、动作服务 |
| OCP 求解器 | `bolza/`（`libbolza`） | DDP、IPM、Frank-Wolfe、MPC 等最优控制 |

规划栈借鉴 MoveIt 的分层：`model/` 管 URDF/SRDF 与正运动学，`motion/` 分碰撞、动力学、执行、
运动学、场景与伺服，`dispatch/` 提供动作服务、`MoveGroupInterface` 与 `PlanningSceneInterface`。

| MoveIt2 | automanip | 取舍 |
|---|---|---|
| 适配器链、OMPL/CHOMP/STOMP/Pilz/Cartesian | 同构插件 | 无 rclcpp / TF，约束坐标用 `frame_poses` |
| `MoveGroupInterface` / `PlanningSceneInterface` | 进程内同类 API | 跨进程走 `/automanip/move` |
| SRDF `<group_state>`、笛卡尔 `max_step`、执行重规划 | 已对齐 | `AllowReplanning` 走执行器 retries |
| 多末端 pose、`Check*` 适配器、轨迹约束、近似 IK、look-around | 已对齐 | Check 只拒绝不修复；扫视用 `look_poses` 或 `look_around_sweep` |
| `pipeline_id`、进程内命名路径约束、Pick/Place | 已对齐 | 额外流水线写 `ManipulationOptions.pipelines` |
| hybrid planning、warehouse、RViz、ros2_control、Python | 不做 | 都绑在 ROS 上 |

## 规划流水线

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["/automanip/move"] --> B["场景与模型"]
  B --> C["请求适配器"]
  C --> D["规划器"]
  D --> E["响应适配器"]
  E --> F["执行"]
  F --> G["/joint_states"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C entry
  class D,E,F process
  class G data
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

请求适配器（规划前）：`resolve_constraint_frames` → `fix_workspace_bounds` →
`check_stacked_constraints` → `fix_start_state_bounds` → `fix_start_state_collision` →
`fix_start_state_path_constraints`。约束坐标用 `frame_poses` 与链路 FK，不走 ROS TF。

响应适配器（规划后）：`dense_sample` → `time_parameterization` →
`limit_max_cartesian_speed` → `validate_path` → `check_constraints` →
`display_motion_path`。显示话题是 autolink `/automanip/display_planned_path`。
可选 `ruckig_smoothing`；默认 `time_parameterization` 已含 Ruckig。

| 规划器 | 适合 | 说明 |
|---|---|---|
| `pilz_ptp` / `lin` / `circ` | 工业节拍 | 点到点、直线、圆弧，结果确定 |
| `ompl` | 复杂障碍 | 采样式规划，时间换成功率 |
| `chomp` | 平滑轨迹 | 以优化为主，依赖初值 |
| `stomp` | 噪声鲁棒 | 随机优化，适合带约束的路径 |

顺序不能随意换：先把约束与工作空间改到规划系并修好起点，再规划；规划后再加密、时间参数化、
限末端速度并校验。跳过 `time_parameterization` 则轨迹没有时间戳，控制器无法执行。

## 数学原理

规划器给出一条几何路径 $q(s)$，时间参数化要解出 $s(t)$，使速度与加速度都在限值内：

$$
\dot q=\frac{dq}{ds}\dot s,\qquad \ddot q=\frac{d^2q}{ds^2}\dot s^2+\frac{dq}{ds}\ddot s
$$

约束写成 $\lvert\dot q\vert\le v_{\max}$、$\lvert\ddot q\vert\le a_{\max}$，求最快可行的时间律。
`time_parameterization` 适配器做的就是这件事；跳过它，轨迹只有几何没有时间戳，控制器无法执行。

`bolza` 处理另一类问题——带动力学的最优控制：

$$
\min_{x_{0:N},u_{0:N-1}}\ \sum_{k=0}^{N-1} l(x_k,u_k)+l_f(x_N)\quad
\text{s.t.}\ x_{k+1}=f(x_k,u_k),\ c(x_k,u_k)\le 0
$$

DDP 用 Riccati 回传近似二次代价，IPM 与 SQP 处理硬约束，MPC 在每个控制周期滚动求解一次。

## bolza 的十个模块

| 模块 | 作用 |
|---|---|
| `core`、`oc` | 问题描述、变量与求解接口 |
| `ddp`、`ipm`、`frank_wolfe` | 三类求解器 |
| `mpc`、`mpcnet` | 滚动时域与学习型近似 |
| `perceptive` | 带感知约束的变体 |
| `pinocchio`、`bilevel` | 动力学后端与双层问题 |

`examples/` 里有五个带动图的示例：`cartpole_demo`、`ballbot_demo`、`quadrotor_demo`、
`legged_robot_demo`、`mobile_manipulator_demo`，覆盖倒立摆、球上平衡、四旋翼、四足步态与移动机械臂；
另有不带动图的 `double_integrator_demo`。

## 笛卡尔路径与轨迹优化

规划请求里新增的三组字段把「笛卡尔插值」与「关节空间后优化」分开：`cartesian_options` 控制插值，
`trajectory_optimizers` 排优化阶段，`MotionPlanResponse.cartesian_fraction` 回报笛卡尔完成度。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `max_step` | double，0.01 m | 平移插值步长 | 过大时路径分段变粗；负值被拒 |
| `max_rotation_step` | double，0.05 rad | 旋转插值步长 | 同上 |
| `jump_threshold` | double，0 | 接缝关节跳变上限，按平均步长的倍数计 | 超过即失败；0 表示关闭该检查 |
| `revolute_jump_threshold` | double，0 rad | 旋转关节单步增量上限 | 非零且关节类型未知时直接失败 |
| `prismatic_jump_threshold` | double，0 m | 移动关节单步增量上限 | 同上 |
| `translational_precision` | double，0.001 m | 中点位置偏差上限 | 精度不足时继续细分直到上限 |
| `rotational_precision` | double，0.01 rad | 中点姿态偏差上限 | 同上 |
| `max_resolution` | double，1e-5 | 单段细分占比上限，取值 (0, 1] | 大于 1 直接拒绝 |

`trajectory_optimizers` 是有序阶段列表，只接受 `chomp` 与 `stomp`，并有三条约束：

1. 主规划器必须产出关节空间路径；带 `cartesian_waypoints`、`sequence` 或 `goal_pose` 时报错。
2. 适配器链里必须恰有一个 `time_parameterization`，否则返回 `INVALID_MOTION_PLAN`。
3. `planning_time` 按剩余阶段数均分，任一阶段失败即整体失败。

笛卡尔结果不能进入优化阶段：`cartesian_fraction != 0` 时返回 `INVALID_MOTION_PLAN`。
该字段只接受 0 或 1，介于两者之间以 `Incomplete Cartesian trajectory` 失败。

`ManipulationAction.Goal.replan_attempts` 是环境变化导致轨迹失效后的重试次数，0 表示不重规划。
只有「带硬件反馈的关节轨迹控制器 + 单目标」允许设非零，否则以 `INVALID_GOAL_CONSTRAINTS` 拒绝。

## 数据流与接口

| 通道 | 方向 | 内容 |
|---|---|---|
| `/robot_description` | 出 | URDF，供 autoviz 画模型 |
| `/joint_states` | 进 | 当前关节位置与速度 |
| `/arm_controller/joint_trajectory` | 出 | 时间参数化后的轨迹 |
| `/automanip/move` | 进 | 动作入口，返回执行结果 |

示例通过 autolink 把这四类数据接到 autoviz：固定坐标系设 `map`，RobotModel 的描述话题填
`/robot_description`，就能在 3D 视图里看到规划与执行的闭环。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `planner_id` | string，`pilz_ptp` | 选规划器 | 写了未注册的名字时规划直接失败 |
| `planning_time_milliseconds` | int，2000 | 单次规划时间上限 | 过短时复杂场景频繁超时 |
| `goal_joint_tolerance` | double，0.01 rad | 关节目标容差 | 过松时到位姿态偏 |
| `goal_position_tolerance` | double，0.001 m | 末端位置容差 | 过松时抓取点偏移 |
| `max_velocity` / `max_acceleration` | double，1.0 / 2.0 | 关节速度与加速度上限 | 超过驱动器能力时轨迹不可执行 |
| `collision_detector` | string，`fcl` | 碰撞检测后端 | 未编译时回退 `aabb` |
| `pipeline_id` | string，`pilz` | 默认规划流水线 | 未知 id 时规划失败 |
| `execution_deviation_tolerance` | double，0.05 | 执行到位窗口 | 0 在硬件模式会默认成 0.05 |
| `execution_timeout_seconds` | int，30 | 执行超时 | 过短时长轨迹被判失败 |
| `enable_loopback` | bool，true（产品 conf） | 假硬件回放关节 | 真机必须设 false |

时间参数化的结果还要满足 `max_translational_velocity`（0.5 m/s）与旋转限值，这两个是末端空间的
约束，与关节限值共同决定轨迹快慢。

## 使用指南

机械臂产品路径与 bolza 的 cartpole 示例分开。先生成或核对准 `manipulation.pb.txt`，再起规划进程：

```bash
# 从 URDF/SRDF 写出 conf（校验组名、base/tip、控制器话题）
automanip.manipulation.setup --urdf=share/automanip/test_data/test_arm.urdf \
  --srdf=share/automanip/test_data/test_arm.srdf --out=share/automanip/conf

# 规划执行进程（默认 enable_loopback，假硬件回放 /joint_states）
automanip.manipulation --flagfile=share/automanip/conf/manipulation.pb.txt

# 开箱动作：SRDF named pose home→ready
automanip.cli status
automanip.cli list-poses
automanip.cli move-named ready
automanip.cli stop   # 确认指令停发，不是急停
automanip.cli checklist --urdf=share/automanip/test_data/test_arm.urdf \
  --srdf=share/automanip/test_data/test_arm.srdf
```

动作入口 `/automanip/move`。请求可设 `pipeline_id` 为 `pilz` 或 `ompl`，或 `named_state`（如 `ready`）。规划失败时 `error` 是短因，`detail` 带适配器名或 IK 位姿。没有新鲜 `/joint_states` 时执行返回 `ROBOT_STATE_STALE`。`/automanip/ready` 为 Bool。真机关闭 `enable_loopback`。`automanip.cli add-box` 往场景加障碍。

autoviz：**Panels → Manipulation**，布局对齐 MoveIt2 RViz MotionPlanning 插件：Planning（当前关节为起点、SRDF named state 为目标、Plan / Execute / Plan & Execute / Stop）、Scene（碰撞盒增删）、Context（pipeline / planner / 固定坐标系与 RobotModel）。`/automanip/display_planned_path` 是关节轨迹，臂姿走 `/joint_states`。看不到模型时先查 URDF。

MuJoCo 植物（不要和 loopback 同时写 `/joint_states`）：

```bash
python3 src/autonomy/autosim/scripts/run.py \
  -c src/autonomy/autosim/config/manip_mujoco.yaml
automanip.manipulation --flagfile=src/autonomy/automanip/automanip/conf/manipulation_mujoco.pb.txt
automanip.cli move-named ready
```

`manipulation_mujoco.pb.txt` 里 `enable_loopback: false`。autoviz 的 **Fixed Frame** 设为 `base_link`（或 `odom`），显示 RobotModel。

点云占据默认关闭（`occupancy_from_point_cloud`）。有深度相机时打开，并设 `occupancy_point_cloud_topic`。碰撞配置写 `fcl`，未编译时进程回退 `aabb`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即报 URDF 读取失败 | `robot_description` 路径不对 | 用安装后的 `share/` 路径 |
| 规划总是失败 | 目标不可达或初始状态在碰撞里 | 先查场景与起始位姿 |
| 轨迹发出但不动 | 控制器 id 或话题不匹配 | 核对 `controller_id` 与 `trajectory_topic` |
| 执行到一半超时 | 轨迹时长超过 `execution_timeout_seconds` | 放宽超时或降速 |
| 关节状态缺失 | `/joint_states` 没人发 | 先起驱动或仿真 |
| 末端姿态总是差一点 | 容差与规划器不匹配 | 调 `goal_orientation_tolerance`，或换规划器 |

## 小结

机械臂栈分两半：`automanip` 负责「几何路径 + 时间律 + 执行」，`bolza` 负责「带动力学的滚动优化」。
规划器的选择决定成功率与确定性，请求/响应适配器决定轨迹能不能被执行器接受，两者都不可省。

## 延伸阅读

- 机械臂消息字段：[机械臂消息](../14_Commsgs/fields/manipulation.md)
- 求解器全景：[求解器版图](../05_Framework/13_solver_landscape.md)
- 底盘与执行器控制：[控制器总览](04_controller_algorithms.md)

接下来读：[控制综述](06_survey.md)。
