# 机械臂操作栈（automanip）

默认行为：`automanip` 起一个 MoveIt 同构的规划与执行服务，默认加载 `test_arm` 的 URDF / SRDF、
规划组 `arm`、`pilz_ptp` 规划器与 `kdl` 运动学；轨迹发到 `/arm_controller/joint_trajectory`，
动作入口是 `/automanip/move`。

本页范围：两个子包的分工、四类规划器与六个适配器、bolza 的 OCP 求解器、参数与示例运行。机械臂
消息字段见[机械臂消息](../14_Commsgs/fields/manipulation.md)，底盘控制见[控制器总览](04_controller_algorithms.md)。

![目标经场景与规划器变成几何路径，六个适配器补时间律；下方两栏是规划器族与 bolza 的分工](images/fig_manip_pipeline.png)

## 两个子包

| 子包 | 路径 | 职责 |
|---|---|---|
| 规划执行栈 | `automanip/` | 模型、规划、流水线、执行、动作服务 |
| OCP 求解器 | `bolza/`（`libbolza`） | DDP、IPM、Frank-Wolfe、MPC 等最优控制 |

规划栈借鉴 MoveIt 的分层：`model/` 管 URDF/SRDF 与正运动学，`motion/` 分碰撞、动力学、执行、
运动学、场景与伺服，`dispatch/` 提供动作服务与 MoveGroup 风格接口。

## 规划流水线

```text
动作请求 → 场景与模型 → 规划器（pilz / ompl / chomp / stomp）
  → 适配器链（6 个）→ 时间参数化 → 执行 → 关节状态回写
```

| 规划器 | 适合 | 说明 |
|---|---|---|
| `pilz_ptp` / `lin` / `circ` | 工业节拍 | 点到点、直线、圆弧，结果确定 |
| `ompl` | 复杂障碍 | 采样式规划，时间换成功率 |
| `chomp` | 平滑轨迹 | 以优化为主，依赖初值 |
| `stomp` | 噪声鲁棒 | 随机优化，适合带约束的路径 |

适配器链默认六步：`fix_start_state_bounds`、`fix_start_state_path_constraints`、`dense_sample`、
`time_parameterization`、`validate_path`、`check_constraints`。顺序不能随意换：先补齐起点状态，
再加密采样，最后才做时间参数化与校验。

## 数学原理

规划器给出一条几何路径 $q(s)$，时间参数化要解出 $s(t)$，使速度与加速度都在限值内：

$$
\dot q=rac{dq}{ds}\dot s,\qquad \ddot q=rac{d^2q}{ds^2}\dot s^2+rac{dq}{ds}\ddot s
$$

约束写成 $\lvert\dot q
vert\le v_{\max}$、$\lvert\ddot q
vert\le a_{\max}$，求最快可行的时间律。
`time_parameterization` 适配器做的就是这件事；跳过它，轨迹只有几何没有时间戳，控制器无法执行。

`bolza` 处理另一类问题——带动力学的最优控制：

$$
\min_{x_{0:N},u_{0:N-1}}\ \sum_{k=0}^{N-1} l(x_k,u_k)+l_f(x_N)\quad
	ext{s.t.}\ x_{k+1}=f(x_k,u_k),\ c(x_k,u_k)\le 0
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
| `collision_detector` | string，`aabb` | 碰撞检测后端 | 换后端未编译时启动报错 |
| `execution_timeout_seconds` | int，30 | 执行超时 | 过短时长轨迹被判失败 |

时间参数化的结果还要满足 `max_translational_velocity`（0.5 m/s）与旋转限值，这两个是末端空间的
约束，与关节限值共同决定轨迹快慢。

## 使用指南

先编译示例，再起 autoviz，最后跑对应 demo：

```bash
cmake --build build/autonomy -j"$(nproc)" --target \
  cartpole_demo ballbot_demo quadrotor_demo legged_robot_demo mobile_manipulator_demo
export PATH=$PWD/build/autonomy/bin:$PATH
export LD_LIBRARY_PATH=$PWD/build/autonomy/lib:$LD_LIBRARY_PATH
cartpole_demo
```

autoviz 里的三步固定：固定坐标系选 `map`，添加 RobotModel 并把描述话题设为 `/robot_description`，
再确认 `/joint_states` 有数据。三步齐了还看不到模型，先查 URDF 路径而不是查渲染。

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
规划器的选择决定成功率与确定性，六个适配器决定轨迹能不能被执行器接受，两者都不可省。

## 延伸阅读

- 机械臂消息字段：[机械臂消息](../14_Commsgs/fields/manipulation.md)
- 求解器全景：[求解器版图](../05_Framework/13_solver_landscape.md)
- 底盘与执行器控制：[控制器总览](04_controller_algorithms.md)

接下来读：[控制综述](06_survey.md)。
