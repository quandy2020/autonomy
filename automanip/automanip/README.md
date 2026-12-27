# Manipulation

机械臂运动规划与执行栈。面向固定工位，提供规划、执行监控和 Setup CLI lite。真机闭环需要驱动配合和联调。

相对 [MoveIt2](https://github.com/ros-planning/moveit2)：算法与接口高度同构；**非**全量产品等价。

布局对齐 [autonomy/planning](../../autonomy/planning/)：根目录 Server/main；`common/` 接口；`planner/<algo>/` 仅算法分桶；`pipeline/` / `constraints/` 为非算法规划基础设施；`model/` / `motion/` / `dispatch/` 分层；文件尾 `AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN`。OCP 见子库 [`bolza/`](../bolza/)。

## 类型约定（automsgs）

运行时状态 / 轨迹 / 位姿 / 场景物体 / 路径约束 **不以平行 POD 定义**，直接使用 `automsgs::msgs::*` 与 `automanip/proto`：

| 概念 | 类型 |
|------|------|
| 关节状态 | `automsgs::msgs::sensor_msgs::JointState` |
| 关节轨迹 | `automsgs::msgs::trajectory_msgs::JointTrajectory` |
| 位姿 | `automsgs::msgs::geometry_msgs::Pose`（`PoseStamped`） |
| 伺服 | `Twist` / `TwistStamped` / `control_msgs::JointJog` |
| 场景物体 | `moveit_msgs::CollisionObject` / `AttachedCollisionObject` |
| 允许碰撞矩阵 | `moveit_msgs::AllowedCollisionMatrix`（场景内另有 O(1) lookup 缓存） |
| 路径约束 | `moveit_msgs::{Joint,Position,Orientation}Constraint` |
| 规划请求线体 | `proto::MotionPlanRequest`（经 `planner::MotionPlanRequest::pb`） |
| 规划响应 / IK / 碰撞结果 | `proto::{MotionPlanResponse,InverseKinematicsOptions,CollisionResult,DistanceResult}` |

`common/`：仅 `*_interface.hpp`（`automanip::common`，对齐 `control/common`）。

`MotionPlanRequest` 在 `pipeline/motion_plan_request.*`（`pb` + 运行时 `shared_ptr`；命名空间仍为 `planner::`）。插件别名在根目录 `plugin_ids.hpp` / `plugin_registry.cpp`。

辅助：`model/joint_state_utilities.hpp`、`motion/scene/collision_object_helpers.hpp`、`motion/kinematics/pose_interpolation.hpp`。复用 `autonomy/common` 与 `autolink/common/file.hpp`。

## 目录结构

```
automanip/automanip/
├── main.cpp / manipulation_main.cpp / manipulation_server.* / manipulation_options.*
├── plugin_ids.hpp / plugin_registry.cpp
├── common/          # 仅 *_interface.hpp
├── proto/           # automanip.proto（非 automsgs wire）
├── model/           # 机器人模型域 + joint_state_utilities / link_forward_kinematics
├── planner/         # 仅算法：pilz / ompl / chomp / stomp
├── utils/           # trajopt 轨迹优化核（chomp/stomp 共用）
├── pipeline/        # PlanningPipeline / adapters / time parameterization / MotionPlanRequest
├── constraints/     # 路径约束检查与采样
├── motion/          # 场景·碰撞·运动学·动力学·执行·伺服
├── dispatch/        # capability + move_group_interface + action_server
├── setup/
└── conf/ launch/ dag/
```

## 目标边界

| 目标 | 状态 |
|------|------|
| 固定工位 runtime | 已实现规划和反馈监控，真机验收待完成 |
| Setup GUI / Bullet / warehouse / RViz | **明确不做** |
| 驱动固件力矩施加 | **模块外**（订阅 `effort_command`） |
| VHACD / TRAC-IK / Octomap | FEATURE 可选 |

## 规划与执行约定

- 规划成功不会更新场景中的实测关节状态。串联多段离线规划时，调用方应显式提供下一段的 `start_state`。
- 启用 `use_joint_trajectory_controller` 时，省略起点的规划要求最近 250 ms 内收到完整的规划组关节位置。按模型关节名重排，缺失、重复或非有限的位置会导致请求失败。离线模式可提供显式起点或设置场景状态。
- 指定的规划器或碰撞检测器无法创建、初始化时返回失败。配置中的 `simple` 控制器仍只记录日志，不能用于真机到位判定。
- 执行前检查整条轨迹的关节名、点维度、数值和相对时间。首点时间为零时，实测起点必须落在 `goal_joint_tolerance` 内，默认 0.01 rad 或 m。启用逐点检查时，单点指令的时间为剩余段时长。
- 话题控制器要求驱动持续发布 `joint_states_topic`。最后一条指令发出且达到计划终点时间后，必须再收到满足目标容差的反馈才会报告成功。超过 `execution_timeout_seconds` 返回超时。反馈时效按照进程的单调时钟接收时间计算，无法识别上游重复发送的旧样本。
- 取消或执行中断时，话题控制器向 `<trajectory_topic>/cancel` 发送 `automsgs.msgs.std_msgs.Bool`，其中 `data=true`。默认路径为 `/arm_controller/joint_trajectory/cancel`。驱动需订阅该话题、停止当前运动并清除待执行指令。此协议尚无停止确认，不能据此判定物理停机。
- Servo 使用空间旋转误差和 SVD 阻尼最小二乘。奇异阈值作用于最小奇异值，旧的可操作度阈值需要重新标定。命令间隔达到 100 ms、反馈超过 250 ms 或轨迹正在执行时，Servo 停止发布运动指令。活动流中断时会向 `/servo_server/delta_joint_cmds/cancel` 请求停止。恢复后需发送新命令。
- 这些默认值用于软件联调。真机使用前须验证驱动侧看门狗、取消响应和独立急停。当前实现不提供硬实时或安全认证保证。

## 回归验证

启用 `AUTOMANIP_BUILD_TEST`、`BUILD_TESTING` 和规划依赖后，可运行以下测试。它们覆盖执行反馈、SVD 求解、Servo 指令断流和基本运动行为。

```sh
ctest --test-dir <build-dir> --output-on-failure -R 'automanip[.](trajectory_execution_manager|damped_least_squares|servo_watchdog|servo)_test'
```

与 MoveIt 2 的规划质量差异尚需在相同模型、场景、限制和时限下测量。当前没有可复现的整体对齐百分比。

## FEATURES

`fcl` / `ompl` / `ruckig` / `kdl` / `urdfdom` / `pinocchio` / `vhacd` / `trac_ik` / `octomap`

## 进程

- `automanip.manipulation` · `/automanip/move` · 协议版本 `kProtocolVersion` · `/automanip/ready`
- `automanip.manipulation.setup`
- `automanip.loopback` · 独立假硬件（默认 conf 已 `enable_loopback: true`，不必另起）
- `automanip.cli` · `status` / `list-poses` / `list-objects` / `move-named ready` / `stop` / `add-box` / `checklist`

黄金 bring-up：`ctest -R automanip.bringup_demo_test`。开箱：`automanip.manipulation`（loopback 回放 `/joint_states`）→ `automanip.cli move-named ready` 或 Autoviz **Panels → Manipulation** 向导。真机或 AutoSim MuJoCo 植物把 `enable_loopback` 设为 false（`manipulation_mujoco.pb.txt`）。默认流水线 `pilz`，备选 `ompl`。

MuJoCo Franka Panda 柜桌往返（腕部 RGB-D、YOLO、Autoviz）：[`docs/mujoco_panda_demo.md`](../../docs/source/09_automanip/04_mujoco_demo.md)，入口 `autosim/scripts/run_manip_demo.py`。

## 文档

| 文档 | 内容 |
|------|------|
| [Automanip 指南](../../docs/source/09_automanip/00_guide.md) | 本章有什么、读哪一页 |
| [MuJoCo 抓取演示](../../docs/source/09_automanip/04_mujoco_demo.md) | Panda 柜桌抓取 + Autoviz |
| [机械臂操作栈](../../docs/source/09_automanip/01_manipulation.md) | 分层与闭环 |

## 非本模块职责

| 项 | 说明 |
|----|------|
| 驱动固件 | 订阅 `/arm_controller/effort_command`，施加力矩 |
| Setup GUI / Bullet / warehouse / RViz | **不做** |
