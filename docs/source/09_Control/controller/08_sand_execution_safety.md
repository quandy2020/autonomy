# SanD 的物理时间轨迹与执行安全

SanD 规划出来的是带物理时间的样条，控制侧要回答的是：这条曲线凭什么能变成轮速指令，又在什么条件下必须停下。
本页按分层、数学、兼容接口、参考与时间、几何与地面、准入、反馈、原生接入、参数、模型接口、执行边界的顺序展开，
每一节只回答一个问题。

## 本期实现

样条数学入口统一为 `autonomy/common/math/bspline.hpp`。控制模块通过
`ClampedCubicBSpline` 构造和采样曲线、计算参数导数与起始控制点；
`TimedBSpline` 负责执行身份、绝对期限和物理时间换算。
`NativeSplineTracker` 将采样后的既有 automsgs `Path` 交给已有
NMPC/MPPI，最终输出既有 `TwistStamped`。这些适配层不另写基函数、
De Boor 求值、导数曲线或控制器求解器。

新增实现位于 `autonomy/control/controller/policy_controller/sand_planner/`。
它检查具有物理时间和明确执行身份的 B 样条，分别处理参考连续性、底盘
运动学、机器人全身占据体积和实测地面支撑。

这套实现随 v2.50 的验证记录入库，日期为 2026-11-18。它覆盖参考拼接、几何准入与接口义务；
实机 jerk、轮地打滑、障碍场景避碰性能都不在其中。

## 职责分层

| 层 | 组件 | 负责 | 不负责 |
|---|---|---|---|
| 曲线数学 | `common/math/bspline.hpp` 的 `ClampedCubicBSpline` | 基函数、采样、参数导数、起始控制点反算 | 物理时间语义与执行身份 |
| 时间与身份 | `TimedBSpline` | 坐标帧、对齐世代、参考 lease、版本、起止时刻、物理时间缩放 | 曲线求值本身 |
| 执行几何 | `execution_esdf.hpp`、`local_ground.hpp` | 不可变 ESDF 快照与实测地面支撑片 | 旧 critic 的评分 |
| 准入 | `ValidateLocalTrajectory` | 六道校验、工作量预算、截止时刻 | 实际轮速执行 |
| 执行 | `AdmitTrackingReference`、`TrajectoryTracker` | 反馈、租约、停止门控、指令校验 | 抢占阻塞的原生求解器 |
| 适配 | `NativeSplineTracker`、`BuildSandPlannerPath` | 采样成 `automsgs` 的 `Path`，交 NMPC/MPPI | 求解器实现 |
| 兼容 | `local_esdf.hpp/.cpp` | 旧 critic 的深度图 ESDF 接口 | 执行准入 |

## 数学原理

准入把整条曲线切成弦段逐一检查，切多细由加速度上界决定。对加速度上界为 $A$ 的 C2 参考，
时长 $h$ 的弦段内，曲线与直线的偏差有界：

$$
\lVert p(t) - \ell_h(t) \rVert \le \frac{A h^2}{8}
$$

系数 $1/8$ 来自弦中点。设 $q(t)$ 为曲线、$\ell_h$ 为两端连线，在 $[0,h]$ 上用带余项的二阶展开：

$$
\left\lVert q\!\left(\tfrac{h}{2}\right)-\frac{q(0)+q(h)}{2}\right\rVert
=\frac{h^{2}}{8}\left\lVert \ddot q(\xi)\right\rVert\le\frac{A h^{2}}{8}
$$

代码里就是这一行：`linear = bounds.linear_acceleration * h * h / 8.0`，角度同式，只是换成
`yaw_acceleration` 与弧度。反解给出切分上限：

$$
h\le\min\left(\texttt{maximum\_segment\_duration},\
\sqrt{\frac{8\,d_{\max}}{A}}\right)
$$

$d_{\max}$ 是 `maximum_linear_deviation`（缺省 0.005 m）；朝向用 `maximum_yaw_deviation`
（缺省 0.005 rad）单独算一遍，角度不是米，两者必须分开设。段长超过任一项即拒绝准入，
而不是把曲线改短。

![段长上限的两段区间](../images/fig_sand_segment_bound.png)

横轴是加速度上界，纵轴是允许段长，分界落在 4 m/s²：低于它由 0.1 s 时长封顶，高于它由 5 mm
偏差封顶。8 m/s² 时只剩 0.071 s，16 m/s² 时 0.050 s——超限的曲线被拒绝，不会被改短。

求导按物理时间缩放，归一化样条参数不会被当成秒。起始 C2 接续由 `StartControlPoints` 反算前三个
控制点：控制层把速度、加速度换算成归一化参数的一、二阶导数，共享数学库用原始结点求解。
换结点或改控制点之后要重跑 `CheckReferenceHandoff`，它验证的是参考拼接，不是轮速连续。


## 保留原生接口

原生 `local_esdf.hpp/.cpp` 仍为已有 SanD critic 提供深度图 ESDF 接口。
新增 `execution_esdf.hpp/.cpp` 构建带来源、时间和对齐证明的不可变执行
几何快照。二者同时编入实际 Control 库；没有通过覆盖旧接口迫使现有
critic 或原有测试改用新的类型。

旧 critic 的优化评分和新增执行准入有不同责任。保留旧 critic 不表示
它已经获得全身、安全停车或实际闭环跟踪证明。

## 参考与时间

`TimedBSpline` 显式保存坐标帧、对齐世代、参考 lease、版本、开始时刻、
持续时间及有效期。求导按物理时间缩放，而非把归一化样条参数当作秒。
姿态采用连续 yaw；轨迹身份不能仅由起点和终点推断。

`PrepareReferenceHandoff` 在计划切换时刻从旧参考求取位置、速度和加速度，
构造候选的 C2 接续条件。完成时间缩放或修改控制点后，需要再次运行
`CheckReferenceHandoff`。这验证参考拼接，不能证明实际轮速指令或机器人
运动已经连续。

## 几何与地面

![六道校验与它们不证明的事](../images/fig_sand_admission.png)

左边六道是 `ValidateLocalTrajectory` 内部的实际顺序，共用一次工作量预算与截止时刻；任何一道
不过都不产出可执行指令。右边三块写的是这六道**没有**覆盖的范围——验收报告里最容易越界的三句
话都在这里被否掉。

真实观测包和定位者提供的 `ExecutionAlignment` 一起输入
`BuildLocalEsdf`。所有射线保留实际采集时间，输入必须属于相同执行帧及
对齐世代。未知体素、体积外部和过期证据阻止准入；自由射线不抹除已保留
的障碍命中。距离下界扣除体素、测量和定位对齐误差。

`BuildLocalGround` 从同一 ESDF 实例携带的真实表面命中拟合支撑片。
没有观测的栅格保持无支撑。拟合检查四象限样本、稳定性、平面残差、坡度、
相邻台阶和落差；名义地面高度不制造地面测量。

全身校验使用包围机器人所有允许姿态和突出部件的柱状包络。
连续弦段检查包含曲率偏离裕度、定位/跟踪误差、反应时间与保守制动距离。
地面和 ESDF 必须固定到同一不可变实例，只有相同版本号仍不足以复用。

## 差速约束与统一准入

`DifferentialDriveLimits` 显式要求轮距、标定版本及左右轮轮缘速度、加速度
和 jerk 限制，同时检查侧向、竖向和倒车限制。
`ValidateDifferentialDrive` 按真实三次样条结点分割物理时间区间，通过
导数界和区间细分验证整个区间，不只验证少量采样时刻。

生产组合入口是：

```cpp
ValidateLocalTrajectory(trajectory, limits, validation_options, safety_options,
                        esdf_snapshot, ground_snapshot, drive_limits, clock);
```

底盘运动学、连续几何、全身和地面校验共用一次工作量预算、区间预算和
截止时刻。中途过期、未知几何、缺少地面支撑或预算耗尽均不发布有效准入。

## 反馈跟踪与停止门控

`AdmitTrackingReference` 调用上述真实组合准入，成功后创建
`AdmittedReference`。它私有保存一份样条副本，并保留实测 ESDF、地面和
底盘约束。调用者后来修改原始 proposal 不会改变已经校验的样条。

`TrajectoryTracker` 由一个串行控制者持有。输入包括原始期限的
`TrackingLease`、同步位姿/轮速/轮加速度反馈、准入参考以及可选实际停止
回执。所有输入必须匹配执行帧、对齐世代、标定版本和时钟域。
```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
stateDiagram-v2
  state "等待停稳回执" as Wait
  state "跟踪中" as Track
  state "停止锁存" as Latched
  [*] --> Wait
  Wait --> Track: 回执匹配且实测支持
  Wait --> Latched: 等待期间机器人已移动
  Track --> Latched: 反馈过期 / 心跳缺失 / 租约撤销 / 参考失效 / 误差越界
  Latched --> Wait: 新底盘授权 + 新 grant generation
  classDef wait fill:#fff7ed,stroke:#d97706,color:#1e293b
  classDef track fill:#eff6ff,stroke:#2563eb,color:#1e293b
  classDef latched fill:#fef2f2,stroke:#dc2626,color:#1e293b
  class Wait wait
  class Track track
  class Latched latched
```

三个状态之外没有第四种出口：健康输入重试、写出零指令、收到取消确认都不会清除 `Latched`。

启动也需要停止确认。配置的底盘权威提供匹配 stop request 的回执，并
说明实际停稳时刻和看门狗状态；当前实测位姿速度和轮速还必须支持这个
回执。写出零指令或收到取消确认都不会产生 `kStopped`。已停止租约不能
通过相同 grant generation 恢复执行，新执行需新的底盘授权。

候选替换在计划切换时间重新验证物理 C2，且不允许静默修改机器人包络、
轮距/限制或制动参数。等待初始参考期间，若实际机器人已移动，立即请求
停止。反馈与实际轮速还须满足标定的平面差速关系。

跟踪器返回 `TrackingCommand`，包含参考/租约身份、反馈序号、几何版本、
未来生效时刻和绝对失效时刻。速度值是底盘在该时间窗内执行受限过渡的
终点目标，不是直接立即生效的普通 Twist。轮速及平均过渡斜率检查是必要
约束；连续执行 jerk 和安全制动仍要由实际底盘过渡曲线及独立校验实现。

`TrackingCommandVerifier` 必须验证加入反馈修正后的实际机器人全身、
实测地面及反应/制动扫掠。只检查原始参考不能代替这个回调。回执必须
匹配完整指令并覆盖时限；缺失、异常、未知几何、错配及超时均不输出
可执行指令。外部回调需要自己的有界执行保证，调用者只能检测超时，不能
强制抢占阻塞的回调。底盘也必须独立落实身份、过渡曲线与硬件看门狗，
以处理主进程退出后的失效指令。

## 原生 SanD 跟踪接入

普通 PolicyController 的执行链为 `PolicyController::ComputeVelocityCommands` →
`PolicyPipeline::ComputeCommand` → `PredictTwist` 选出完整样条 →
`NativeSplineTracker` → 现有 `NMPCController` 或 `MPPIController` →
`CommandSafetyFilter` → `ControllerServer::PublishVelocity(TwistStamped)`。
SanD 分支不再把 Q1 的航向角当作角速度，也不直接产生横向/竖向速度。
`action_sequence` 保留实际选中的候选，而不是候选列表第一项。

`native_spline_tracker.hpp/.cpp` 只适配参考与生命周期，不实现求解器。
`BuildSandPlannerPath` 调用 `common/math/bspline.hpp` 中的
`ClampedCubicBSpline<Eigen::Vector3d>::Sample/EvaluateDerivative`，将完整曲线
按推理开始时的真实位姿转换到已有执行坐标系，填充
`automsgs::msgs::nav_msgs::Path` 及 `PoseStamped`。朝向来自切线，首尾点都
保留。复用期间不会随机器人移动重新锚定参考。非有限值、未锚定 Q0、
过大的输入、静止曲线和超过 5 cm 的竖向控制偏移都会被拒绝。

`TimedBSpline` 只保留已有物理时间/身份校验及时间缩放职责。它的求值、
求导及导数控制点全部委托给同一个 `common/math` 实现，局部模块中没有
独立的 de Boor 或样条求导算法。起始 C2 状态的前三个控制点反算同样调用
共享的 `StartControlPoints`：控制层将速度和加速度换算为归一化参数的
一、二阶导数，共享数学库使用原始结点求解，后续控制点保持不变。
共享实现新增显式非均匀结点构造和导数
控制点访问，保留原来的均匀构造与短曲线回退行为。

共享 `ClampedCubicBSpline` 在构造时缓存一至三阶导数控制点和对应的
降阶结点数组。后续 `Evaluate`/`EvaluateDerivative` 读取这些不可变数据，
不再为每个求导采样点重新分配样条存储。标量和固定维度 Eigen 点的求值
不需要样条堆分配；动态点类型自身的代数操作仍可能分配内存。构造、复制、
返回 `DerivativeControlPoints` 的独立副本，以及 `Sample` 的输出数组仍
需要分配，因此此项优化不代表整个规划或控制周期没有分配。

代价是每条曲线额外保存三个导数曲线，空间复杂度仍为 O(N)。均匀和
非均匀结点共用相同缓存路径，C2 连续性、结点处右侧 jerk 求值和物理
时间缩放保持原有语义。缓存不引入可变的延迟初始化，多个线程可以对同一
稳定实例进行 const 求值；并发赋值或销毁仍须由调用者同步。

使用既有 `ControllerOptions.nmpc_controller_options` 和
`mppi_controller_options` 配置实际求解器。`policy_controller_options`
只新增两个标量配置字段：

```text
policy_controller_options {
  sand_tracker: "NMPCController"  # 默认；可替换为 "MPPIController"
  sand_replan_period: 0.1         # 秒，默认 0.1，最大 1.0
}
```

MPPI 使用既有 `DiffDrive` 模型。Configure/Activate/Deactivate/Cleanup
传递给实际原生控制器；Reset、路径替换、模型替换、受阻和失败均清除
参考。每次生成调用原生 `SetPlan(Path)`，每个控制周期调用原生
`ComputeVelocityCommands(PoseStamped, TwistStamped, ...)`。原生 NMPC
`SetPlan` 会重置 warm start；本适配保留这一行为，相关效率需实测。
局部端点不是任务终点，任务完成仍由外层 PolicyController 的原始目标判断。

底盘禁止倒车时，既有 `mppi_controller_options` 需显式设置 `vx_min: 0`。
该配置字段保持编号 8，新增 presence 以区分“省略”与“明确为零”：省略
仍采用原来的 -0.35 m/s 默认值，已有非零设置保持原语义。
优化器在 Savitzky-Golay 滤波后重新施加既有速度、加速度及运动模型约束，
滤波历史保存实际约束后的指令。滤波本身可能越过约束边界，不能将其
输出直接当作底盘允许的速度；再次约束同样不构成连续执行 jerk 的证明。

SanD 扩散按单调时钟的周期缓存；观测编码、新鲜度检查、反馈控制和安全
过滤仍逐控制周期执行。缓存原始期限不由 Compute 续期。消息采集/接收
时间使用 system clock 秒，执行耗时和扩散周期使用 steady clock，避免
将两个 epoch 混用于 age 检查。采集设备和进程需使用一致的消息时钟。

| 条件 | 处理 |
|---|---|
| 缺 `twist` 字段、无采集时间或帧不是 body | 拒绝该反馈 |
| 只有 Header 的默认里程计消息 | 拒绝 |
| 位姿不在已有 costmap 坐标系 | 拒绝 |
| 优化失败、未写入 Twist、非平面输出 | 丢弃原生输出 |
| 参考过期、反馈过期或超预算 | 丢弃并强制零速度 |
| 实测 Twist 含非有限值 | 拒绝 |
| 必需观测被零填充 | 不授权运动 |

三条补充：求解完成后重查反馈年龄；微小实测残差交给运动模型，不截断成零；原生失败或安全
否决会清掉参考复用标志与上一周期先验。`TwistStamped` 仍由既有 ControllerServer 发布，
没有新增协议。

## 严格准入后的原生求解入口

`TrajectoryTracker::TickWithController(input, clock, verifier, native.TrackingCallback())`
将既有 NMPC/MPPI 接入原来的轨迹准入、授权与停稳状态机。它先通过私有 `AdmittedReference`、
实测反馈、执行租约和物理 C2 切换检查，再调用原生控制器；启动停稳未确认、参考尚未开始或
授权已撤销时不调用求解器。原有 `Tick` 接口继续保留。显式原生入口缺少
回调、求解失败、超时或抛出异常时锁存停止请求，不回退原有反馈公式。

`BuildAdmittedPlannerPath` 通过 `TimedBSpline::Evaluate` 采样已准入参考，
所有样条求值仍由 `common/math/bspline.hpp` 完成。它保留原非均匀结点、
绝对 XYZ、连续 yaw、执行坐标系及原采样时刻，不随当前位置重新锚定。
整个参考以 64 点的既有 `automsgs::msgs::nav_msgs::Path` 交给原生 `SetPlan`。
采样点的时间戳不使 NMPC/MPPI 自动具有严格物理时间跟踪能力。静止几何
不生成伪造路径，应由独立的停止或旋转执行动作处理。

`NativeSplineTracker::SolveTrackingCommand` 将已验证反馈转换为既有
`PoseStamped` 和 `TwistStamped`。世界线速度按实际 yaw 转为 body frame，
保留实测侧向/竖向残差。采集时间转换为纳秒时向下取整，不通过舍入将
测量时间变成未来时间；原有反馈新鲜度检查不放宽。原生参考复用保持
原准入实例与证据期限，`Compute` 不续期轨迹、租约或地图证据。

| 预算 | 值 | 计入什么 |
|---|---|---|
| 原生求解 | 20 ms | 路径采样、设置与求解 |
| 指令校验 | 5 ms | 独立预算，不被未用完的求解时间延长 |

最早生效时刻预留两段预算；绝对失效仍受 40 ms 指令窗口、轨迹/几何/租约期限、看门狗与待切换
参考共同限制。超时只能检测，不能抢占阻塞的求解器；外部看门狗仍必需。求解后与独立校验后都要
重查时钟、参考所有权与反馈年龄。

原生返回的 `TwistStamped` 是候选。回调只把 body-forward 速度和 yaw rate
写入现有内部 `TrackingCommand`，不能修改参考、执行身份、反馈序号、
地图版本或原始生效/失效时刻。跟踪器继续验证标定轮速、轮加速度、轮
jerk 的必要过渡界，并把实际候选交给 `TrackingCommandVerifier` 验证
全身、地面和停车扫掠。只有这些门控全部通过才返回可执行结果。
本次没有增加 automsgs 消息；内部期限契约仍需底盘执行者完整落实。

## 数据流与接口

这一层把「几何参考」升级成「带身份与期限的执行参考」，每一步都有可拒绝的接口：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  IN["深度图 / 代价地图 / 轮速反馈"] --> GEO["执行几何快照：ESDF + 地面 + 标定版本"]
  GEO --> TS["TimedBSpline：帧、世代、lease、版本、生效时刻"]
  TS --> AD["AdmitTrackingReference"]
  AD --> AR["AdmittedReference：私有副本"]
  AR --> TRK["原生跟踪 NMPC / MPPI"]
  TRK --> TC["TrackingCommand：身份与失效时刻"]
  TC --> VF["TrackingCommandVerifier"]
  VF --> CH["底盘过渡曲线"]
  CH --> CMD["指令"]
  GEO -.->|帧或世代不符| X1["拒绝准入"]
  TS -.->|lease 撤销或版本过期| X2["锁存停止"]
  TRK -.->|反馈过期或重放| X2
  VF -.->|错配、超时、未知几何| X2

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class AD,AR,TRK,TC,VF,CMD process
  class IN,GEO,TS data
  class X1,X2 failure
  class CH external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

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

## 参数

配置分两处：`policy_controller_options` 里两个字段，跟踪与校验的数值界在 `TrajectoryTrackerOptions`
与 `TrajectoryValidationOptions` 两个结构里。缺省值来自 `policy_controller.proto` 与对应头文件。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `sand_tracker` | string，空串 | 选原生后端：空串用 `NMPCController`，也可写 `MPPIController` | 写别的值直接抛 `invalid_argument` |
| `sand_replan_period` | double，0.1 s，上限 1.0 | 样条生成周期；反馈与安全仍按 `controller_frequency` 跑 | 调大后参考更新变慢，急弯处跟踪误差上升 |
| `maximum_segment_duration` | double，0.1 s | 单条弦段的最大时长 | 调大则弦段更长，$A h^2/8$ 的偏差界变松 |
| `maximum_linear_deviation` | double，0.005 m | 弦段允许的 XYZ 偏差 | 调大则更大的直线化误差也放行 |
| `maximum_yaw_deviation` | double，0.005 rad | 弦段允许的朝向偏差 | 同上，作用在 yaw 上 |
| `maximum_segments` | unsigned，4096，上限 65536 | 一次准入的切分与校验工作量 | 耗尽即拒绝准入，长路径要么缩短要么放宽 |
| `maximum_feedback_age` | double，0.05 s | 反馈的最大年龄 | 调大后过期测量仍被采纳 |
| `command_duration` | double，0.04 s | 单条指令的最大有效期 | 调长等于让底盘更久地执行旧指令 |
| `controller_budget` | double，0.02 s | 原生求解预算 | 与校验预算相加，超时锁存停止 |
| `validation_budget` | double，0.005 s | 指令校验的独立预算 | 调小则复杂几何下频繁拒绝 |
| `maximum_position_error`、`maximum_yaw_error` | double，0.02 m、0.05 rad | 跟踪误差上限 | 调大后偏差更大的跟踪仍算健康 |
| `stopped_velocity`、`minimum_stopped_duration` | double，0.002 m/s、0.1 s | 停稳判据 | 调小则更难确认停稳，启动一直等 |

配置文件 `autonomy/control/conf/controller.pb.txt` 里 `sand_replan_period` 取 0.2，比缺省更保守。

## 使用指南

启用路径只有一条：控制器仍挂 `policy_controller`，把 `sand_tracker` 指向原生后端。

```text
policy_controller_options {
  config_path: "autonomy/control/testdata/sand_planner/policy_config_sand_planner_toy.pb.txt"
  sand_tracker: "NMPCController"
  sand_replan_period: 0.2
  image_topic: "/camera/depth/image_raw"
  scan_topic: "/scan"
}
```

`sand_tracker` 只接受空串、`NMPCController`、`MPPIController`；写别的值在初始化时抛 `invalid_argument`。
`sand_replan_period` 在仓库配置里取 0.2，比缺省 0.1 更保守。

验证分三层，越往下越接近实机：

```bash
# 一、编译期与接口义务
ctest -R 'control.policy_(trajectory_tracker|native_spline_tracker)_test' --output-on-failure

# 二、运行期指令
ctest -R 'control.policy_local_trajectory_safety_test' --output-on-failure
autolink channel hz /cmd_vel
```

`ctest` 全绿只说明接口义务成立；`/cmd_vel` 有输出只说明链路通。停稳回执、看门狗与 jerk 仍需底盘侧
验收，见本页「当前执行边界」。

## 模型接口

2026-11-18 在 SpaceHero 容器内用 ONNX Runtime 直接读取两个实际制品，接口如下。两个文件都只确认了
输入输出，训练来源与组合效果都没有确认。

| 制品 | 输入 | 输出 | 文件事实 |
|---|---|---|---|
| `autonomy/control/conf/models/sand_planner_nomax_denoiser_step.onnx` | `observation_depth [1,4,168,224]`、`observation_goal [1,3]`、`observation_previous_velocity [1,3]`、`sample [1,24]`、`timestep [1]` | `action [1,24]` | 56,276,091 字节；SHA-256 `20988ab3…`；自定义 metadata 为空 |
| DeFM 冻结图 `depth_features.onnx` | `depth_metric [1,1,480,640]` | `normalized_depth [1,3,224,224]`、`patch_tokens [1,256,384]`、`global_feature [1,384]` | 87,268,944 字节；SHA-256 `334320ee…`；位于 `/tmp/autonomy-defm-v2.47/`，不在仓库内 |

当前 SanD 图的原始深度条件不能直接当作 DeFM 的 token 条件；两张图分别可加载，也不等于组合可用，
验证记录里 `defm_conditioned_sand_verified` 为 `false`。

后续组合仍通过已有 RAW 特征入口接入经过验证的条件模型，并复用公共
样条与原生跟踪器。不得通过改 tensor 名称或 reshape，把未适配的 token
送入原始深度输入来宣称组合成立。

模型摘要与录制报告都在 `docs/validation/2026-11-18-v2.50-autosim-model-interfaces.json`。

## 当前执行边界

`Path` 是几何参考，不编码原 SanD 样条的物理时间、速度或加速度。
NMPC/MPPI 根据自己的既有模型、速度约束、优化代价和实时反馈跟踪它；
不能由样条 C2 推断最终 Twist/轮速的 jerk 已受约束。严格时间跟踪、
路径替换的 warm start、实测延迟、跟踪误差及最终速度平滑性仍需验收。

普通 PolicyPipeline 分支仍调用几何参考入口，复用原控制器的 costmap
碰撞检查和 PolicyPipeline 安全过滤。新的显式回调入口已经让 NMPC/MPPI
消费 `AdmittedReference`，但普通 Pipeline 尚未组装这套严格状态机。
独立实际指令扫掠的生产供应者、底盘授权/停稳权威和硬件 watchdog
仍需由应用接通。
普通 `TwistStamped` 不携带这些执行证据；写出零速度不是实际停稳回执。
这些边界不能用原生 NMPC/MPPI 测试通过替代，不能丢弃内部执行期限后
立即发布普通 Twist 并声称严格门控已经接通。

源码与模型约束测试也不验证轮地打滑、负载或材料承载，不能据此宣布
机器人执行安全或平滑性已经通过实机验收。

检查入口是五个场景程序，源文件与可执行文件同名：`differential_drive_test`、
`timed_trajectory_test`、`local_ground_test`、`local_trajectory_safety_test`、
`trajectory_tracker_test`。

原生适配另在 `native_spline_tracker_test.cpp`，覆盖：

- automsgs 消息与固定参考；
- 默认反馈拒绝、生命周期、晚到命令拒绝、空输出拒绝；
- 实际 NMPC/MPPI 求解，且工作时长计入截止时间。

几条边界要记住：

- 准入夹具用宽轮动态界，只验证求解与接口义务，不代表实机标定或 jerk 通过。
- 求解夹具显式填充自由空间、保留 `CostCritic`、`consider_footprint=false`，只验证接入与求解。
- 跟踪器测试用真实点云解码、ESDF、地面与准入；扫掠、底盘授权与定位回执是受控依赖，
  不能替代实机验收。

部署与原生检查见 [验证记录](../../17_Tasks/11_native_exploration_validation.md)。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 初始化抛 `invalid_argument` | `sand_tracker` 写了未支持的名字 | 改成空串、`NMPCController` 或 `MPPIController` |
| 准入一直拒绝 | 几何帧、对齐世代或标定版本不匹配 | 查快照来源，不要先放宽偏差界 |
| 启动长时间等待 | 缺底盘停稳回执 | 接底盘授权与回执，零速写出不算回执 |
| 指令不输出 | 回执缺失、几何未知或校验超时 | 看 `validation_budget` 与回调耗时 |
| 跟踪中途锁存停止 | 反馈过期、lease 撤销或误差越界 | 恢复健康输入后重新申请授权 |
| 急弯跟踪偏差大 | `sand_replan_period` 过大 | 降到 0.1 附近，或提高控制频率 |

停止是锁存语义：输入恢复不会自动解除，必须走新的底盘授权。把「零速」当「已停稳」是最常见的误判。

## 小结

SanD 在控制侧分两件事：旧的 `local_esdf` 继续给 critic 打分，新的 `ExecutionAlignment` 加
`BuildLocalEsdf` 与 `BuildLocalGround` 构成不可变的执行快照，负责准入。样条数学统一走
`common/math/bspline.hpp`，`TimedBSpline` 保存帧、对齐世代、版本与有效期，求导按物理时间缩放。

这些检查验证的是参考拼接、几何与接口义务；轮速指令连续、实机 jerk 达标、障碍场景避碰性能
都不在覆盖范围内，需要单独验收。

## 延伸阅读

- 执行侧的原生输入：[探索局部控制的原生输入与命令校验](09_native_exploration_io.md)
- 条件头怎么训：[冻结 DeFM 的 SanD 条件头训练](10_defm_sand_training.md)
- 控制器本体：[Policy 控制器](07_policy_controller.md)
