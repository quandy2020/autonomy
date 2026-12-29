# SanD 执行安全

SanD 规划给出的是带物理时间的样条。控制侧要回答两件事：这条曲线凭什么能变成轮速指令，又在什么条件下
必须停下。整条链路分三层：共享曲线数学、准入校验、原生跟踪。

| 层 | 组件 | 负责（不管哪部分） |
|---|---|---|
| 曲线数学 | `common/math/bspline.hpp` | 基函数、采样、参数导数、起点反算；不管物理时间 |
| 时间与身份 | `TimedBSpline` | 帧、对齐世代、lease、版本、起止时刻；不管求值 |
| 执行几何 | `execution_esdf.hpp`、`local_ground.hpp` | 不可变 ESDF 与地面支撑片；不做旧 critic 评分 |
| 准入与执行 | `ValidateLocalTrajectory`、`TrajectoryTracker` | 六道校验、反馈、租约、停止门控；不管轮速 |
| 适配 | `NativeSplineTracker`、`BuildSandPlannerPath` | 采样成 `Path` 交 NMPC/MPPI；不实现求解器 |

新增实现在 `autonomy/control/controller/policy_controller/sand_planner/`，随 v2.50 入库（2026-11-18）。
它覆盖参考拼接、几何准入与接口义务；实机 jerk、轮地打滑、避碰性能都不在其中。

## 数学原理

准入把整条曲线切成弦段逐一检查，切多细由加速度上界决定。加速度上界为 $A$ 的 C2 参考，在时长 $h$ 的
弦段内，曲线与两端连线的偏差有界：

$$
\lVert p(t) - \ell_h(t) \rVert \le \frac{A h^2}{8}
$$

系数 $1/8$ 来自弦中点：在 $[0,h]$ 上用带余项的二阶展开代入中点即可。代码里就是一行
`linear = bounds.linear_acceleration * h * h / 8.0`，角度同式，换成 `yaw_acceleration` 与弧度。
反解给出切分上限：

$$h\le\min\big(\texttt{maximum\_segment\_duration},\ \sqrt{8\,d_{\max}/A}\,\big)$$

$d_{\max}$ 是 `maximum_linear_deviation`（缺省 0.005 m）；朝向用 `maximum_yaw_deviation`（缺省
0.005 rad）单独算一遍，两者不是同一量纲。段长超过任一项即拒绝准入，而不是把曲线改短。

![段长上限的两段区间](../images/fig_sand_segment_bound.png)

横轴是加速度上界，纵轴是允许段长，分界在 4 m/s²：低于它由 0.1 s 封顶，高于它由 5 mm 偏差封顶。
8 m/s² 时只剩 0.071 s，16 m/s² 时 0.050 s。

**六道校验。** `ValidateLocalTrajectory` 内部按固定顺序查六项，共用一次工作量预算与截止时刻：

![六道校验与它们不证明的事](../images/fig_sand_admission.png)

| 校验 | 看什么 | 不过的含义 |
|---|---|---|
| 执行几何 | ESDF 帧、对齐世代、采集时间、版本 | 证据不属于当前执行帧 |
| 地面支撑 | 四象限样本、残差、坡度、台阶 | 没有实测支撑，不能动 |
| 全身包络 | 柱状包络覆盖所有允许姿态 | 突出部件可能撞到 |
| 弦段几何 | 曲率偏离、定位误差、反应与制动距离 | 扫掠会压到障碍 |
| 差速限制 | 轮距、标定版本、轮缘速度与加速度 | 底盘跟不上这条曲线 |
| 预算 | 切分数、耗时、截止时刻 | 算不完，只能拒绝 |

右边三块写的是这六道**没有**覆盖的范围。验收报告里最容易越界的说法都在这里被否掉：准入通过不等于
整车执行安全，也不等于平滑性达标。

**差速与统一准入。** `DifferentialDriveLimits` 显式要求轮距、标定版本与左右轮轮缘速度、加速度、jerk
上限，同时查侧向、竖向与倒车限制。`ValidateDifferentialDrive` 按真实样条结点切分物理时间，用导数界
与区间细分验证整个区间，不只抽查几个时刻。生产入口只有这一个：

```cpp
ValidateLocalTrajectory(
    trajectory, limits, validation_options,
    safety_options, esdf_snapshot,
    ground_snapshot, drive_limits, clock);
```

运动学、连续几何、全身与地面校验共用一份预算和截止时刻。中途过期、未知几何、缺地面支撑或预算耗尽，
都不发布有效准入。

## 数据流与接口

一拍走完的路是：深度图、代价地图与轮速反馈 → 执行几何快照（ESDF + 地面 + 标定版本）→ `TimedBSpline`
（帧、世代、lease、版本、生效时刻）→ `AdmitTrackingReference` → `AdmittedReference`（私有副本）→ 原生
NMPC/MPPI → `TrackingCommand`（身份与失效时刻）→ `TrackingCommandVerifier` → 底盘过渡曲线 → 指令。
四个位置能拒绝：帧或世代不符拒绝准入，lease 撤销或版本过期锁存停止，反馈过期或重放锁存停止，
校验错配、超时、未知几何锁存停止。

| 输入 | 内容 | 不匹配时 |
|---|---|---|
| 执行几何 | ESDF、地面、对齐证明 | 帧或世代不符即拒绝准入 |
| 参考样条 | `TimedBSpline`，含 lease 与版本 | lease 撤销、版本过期即锁存停止 |
| 反馈 | 位姿、轮速、轮加速度、反馈序号 | 过期或重放即锁存停止 |
| 停稳回执 | 底盘权威给出的 `kStopped` | 缺回执时启动一直等待 |

| 输出 | 内容 | 说明 |
|---|---|---|
| `AdmittedReference` | 已校验的样条副本 | 调用者改原 proposal 不影响它 |
| `TrackingCommand` | 参考身份、反馈序号、生效与失效时刻 | 不是立即生效的普通 Twist |
| 停止请求 | 锁存状态 | 健康输入重试不会自行清除 |

处理器与跟踪器都不直接写 `/cmd_vel`：最终指令由底盘按过渡曲线执行，协议层只给时间窗内的终点目标。

**停止是锁存语义。** 状态只有三个：等待停稳回执、跟踪中、停止锁存。等待期间机器人已移动，或跟踪中
遇到反馈过期、心跳缺失、lease 撤销、参考失效、误差越界，都进锁存。健康输入重试、写零指令、收到取消
确认都不清除锁存；只有新的底盘授权加新的 grant generation 才回到等待。启动同样要停稳回执：写出零指令
或收到取消确认都不产生 `kStopped`，零速写出只是传输结果。

**原生接入。** 普通 PolicyController 的执行链是 `ComputeVelocityCommands` → `PolicyPipeline::ComputeCommand`
→ `PredictTwist` 选出完整样条 → `NativeSplineTracker` → 现有 `NMPCController` 或 `MPPIController` →
`CommandSafetyFilter` → `ControllerServer::PublishVelocity`。`BuildSandPlannerPath` 用共享
`ClampedCubicBSpline` 采样，按推理开始时的真实位姿转到执行坐标系，填成 64 点的
`automsgs::msgs::nav_msgs::Path`；朝向来自切线，首尾点都保留，复用期间不随机器人移动重新锚定。
非有限值、未锚定 Q0、静止曲线、超过 5 cm 的竖向偏移都会被拒绝。SanD 分支不再把 Q1 航向当角速度，
`action_sequence` 保留实际选中的候选，不是列表第一项。

| 预算 | 值 | 计入什么 |
|---|---|---|
| 原生求解 | 20 ms | 路径采样、设置与求解 |
| 指令校验 | 5 ms | 独立预算，不被未用完的求解时间延长 |

最早生效时刻预留这两段，绝对失效还受 40 ms 指令窗口、轨迹与几何与租约期限、看门狗共同限制。超时只能
检测，不能抢占阻塞的求解器，外部看门狗仍必需。求解后与校验后都要重查时钟、参考所有权与反馈年龄。

## 参数

数值界分两处：`policy_controller_options` 里两个字段，其余在 `TrajectoryTrackerOptions` 与
`TrajectoryValidationOptions`。缺省值来自 `policy_controller.proto` 与对应头文件。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `sand_tracker` | string，空串 | 选原生后端：空串用 `NMPCController`，也可写 `MPPIController` | 写别的值抛 `invalid_argument` |
| `sand_replan_period` | double，0.1 s，上限 1.0 | 样条生成周期；反馈与安全仍按控制频率跑 | 调大后参考更新慢，急弯误差上升 |
| `maximum_segment_duration` | double，0.1 s | 单条弦段最大时长 | 调大则偏差界变松 |
| `maximum_linear_deviation` | double，0.005 m | 弦段允许的 XYZ 偏差 | 调大则更大的直线化误差放行 |
| `maximum_yaw_deviation` | double，0.005 rad | 弦段允许的朝向偏差 | 同上，作用在 yaw 上 |
| `maximum_segments` | unsigned，4096，上限 65536 | 一次准入的切分与校验量 | 耗尽即拒绝，长路径需放宽或缩短 |
| `maximum_feedback_age` | double，0.05 s | 反馈最大年龄 | 调大后过期测量仍被采纳 |
| `command_duration` | double，0.04 s | 单条指令最大有效期 | 调长等于让底盘更久执行旧指令 |
| `controller_budget` | double，0.02 s | 原生求解预算 | 与校验预算相加，超时锁存停止 |
| `validation_budget` | double，0.005 s | 指令校验的独立预算 | 调小则复杂几何下频繁拒绝 |
| `maximum_position_error` / `maximum_yaw_error` | double，0.02 m / 0.05 rad | 跟踪误差上限 | 调大后偏差更大仍算健康 |
| `stopped_velocity` / `minimum_stopped_duration` | double，0.002 m/s / 0.1 s | 停稳判据 | 调小则更难确认停稳，启动一直等 |

仓库配置 `autonomy/control/conf/controller.pb.txt` 里 `sand_replan_period` 取 0.2，比缺省更保守。

## 使用指南

启用路径只有一条：控制器仍挂 `policy_controller`，把 `sand_tracker` 指向原生后端。

```text
policy_controller_options {
  config_path: "autonomy/control/testdata/sand_planner/"
               "policy_config_sand_planner_toy.pb.txt"
  sand_tracker: "NMPCController"
  sand_replan_period: 0.2
  image_topic: "/camera/depth/image_raw"
  scan_topic: "/scan"
}
```

`sand_tracker` 只接受空串、`NMPCController`、`MPPIController`，别的值在初始化时抛 `invalid_argument`。
底盘禁止倒车时，`mppi_controller_options` 要显式写 `vx_min: 0`；省略仍是 -0.35 m/s 的旧缺省。

验证分三层，越往下越接近实机：

```bash
# 一、编译期与接口义务
ctest -R 'control.policy_trajectory_tracker_test' \
      --output-on-failure
ctest -R 'control.policy_native_spline_tracker_test' \
      --output-on-failure

# 二、运行期指令
ctest -R 'control.policy_local_trajectory_safety_test' \
      --output-on-failure
autolink channel hz /cmd_vel
```

`ctest` 全绿只说明接口义务成立；`/cmd_vel` 有输出只说明链路通。停稳回执、看门狗与 jerk 仍要底盘侧
验收。五个场景程序的源文件与可执行文件同名：`differential_drive_test`、`timed_trajectory_test`、
`local_ground_test`、`local_trajectory_safety_test`、`trajectory_tracker_test`。

**模型制品接口。** 在容器内用 ONNX Runtime 直接读过两个实际制品，只确认输入输出，未确认训练来源与组合
效果。

| 制品 | 输入 | 输出 | 文件事实 |
|---|---|---|---|
| `sand_planner_nomax_denoiser_step.onnx` | 五项：深度、目标、上一速度、`sample`、`timestep` | `action [1,24]` | 56,276,091 字节；SHA-256 `20988ab3…` |
| `depth_features.onnx`（DeFM 冻结图） | `depth_metric [1,1,480,640]` | 归一化深度、patch tokens、global feature | 87,268,944 字节；SHA-256 `334320ee…` |

SanD 图的五项输入形状：

```text
observation_depth             [1, 4, 168, 224]
observation_goal              [1, 3]
observation_previous_velocity [1, 3]
sample                        [1, 24]
timestep                      [1]
```

SanD 图的原始深度条件不能直接当作 DeFM 的 token 条件。两张图分别可加载，不等于组合可用，验证记录里
`defm_conditioned_sand_verified` 为 `false`。组合必须走已有的 RAW 特征入口，不得改 tensor 名称或 reshape
冒充。接口是否成立由本地八项张量契约测试判定，测试随代码一起跑。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 初始化抛 `invalid_argument` | `sand_tracker` 写了未支持的名字 | 改成空串、`NMPCController` 或 `MPPIController` |
| 准入一直拒绝 | 几何帧、对齐世代或标定版本不匹配 | 查快照来源，别先放宽偏差界 |
| 启动长时间等待 | 缺底盘停稳回执 | 接底盘授权与回执，零速写出不算回执 |
| 指令不输出 | 回执缺失、几何未知或校验超时 | 看 `validation_budget` 与回调耗时 |
| 跟踪中途锁存停止 | 反馈过期、lease 撤销或误差越界 | 恢复健康输入后重新申请授权 |
| 急弯跟踪偏差大 | `sand_replan_period` 过大 | 降到 0.1 附近，或提高控制频率 |

**执行边界。** `Path` 只是几何参考，不编码原样条的物理时间、速度与加速度；不能由样条 C2 推断最终轮速
的 jerk 已受约束。普通 `TwistStamped` 不携带这些执行证据，写出零速不是停稳回执。普通 PolicyPipeline
分支仍走几何参考入口，尚未组装这套严格状态机；独立指令扫掠、底盘授权与硬件看门狗仍需应用侧接通。
检查夹具用宽轮动态界、`consider_footprint=false` 的代价地图，只验证接入与求解，不代表实机标定或 jerk
通过，也不能替代轮地打滑与负载的实机验收。部署与原生检查见
[验证记录](../../../Meta/validation/17_native_rgbd_platform.md)。
