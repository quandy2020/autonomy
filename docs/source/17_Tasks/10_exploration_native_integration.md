# 探索任务的原生接入与协作许可

原生接入涉及会话工厂、任务协作许可与部署核查三件事，任何一件缺位都只能停在离线验证。本页列的是实际部署前必须逐条确认的边界。

## 实际应用组装的核查边界

2026-11-18 对远端源码的检查确认，`task_main.cpp` 当前只创建、配置和
启动 TaskServer，没有配置探索会话。远端 TaskServer 公开的
`exploration()` 和 `node()` 可直接用于上面的原生工厂；本地 TaskServer
头文件中的 `ConfigureExplorationSession`
便利包装尚未同步，不能将它当作远端已经存在的调用入口。

远端 TaskServer 当前探索桥接使用旧的 `SetSubmitNavigation` 和
`SetNavigationProbe`。原生 NavigationTask 新增的
`SubmitGoalWithMotionPermit` 提供协作许可准入，按身份结果和取消分别复用
`GetResultForTask` 和 `CancelForTask`。v2.42 的 `TaskScheduler::RegisterTask`
已在实际导航、探索任务上安装协作准入和按身份结果/取消绑定；注册顺序
不影响服务查找。生产应用仍需调用 `ConfigureNativeExploration` 并提供实际
定位、融合和保存者。当前 `MappingClient`
的 `LoadMap` 只检查地图名，`SetInitialPose` 只接受字段并写日志，二者
不能作为定位或建图成功的回执。MapServer 的静态地图注入/读取接口和
`costmap_2d::saveMapToFile` 可以复用，但文件写入本身不能证明观测前缀已融合。

Argus 的 VisualSlamSystem 有非惯性 RGB-D 跟踪入口和原生消息适配器；
VoxelSlamSystem 的点云模式依赖 IMU，不能直接称为无 IMU 的 LiDAR-only
定位实现。纯点云模式仍须选定并验证实际可用的定位链。上述核查没有修改
map、TaskServer 或替真实生产者制造融合、定位、持久化和停稳证据。

远端 Cartographer 的原生 `SensorBridge::HandlePointCloud2Message` 会将
点云送入 rangefinder 管线，`LocalTrajectoryBuilder2D::AddRangeData`
在 `use_imu_data=false` 时可以从点云时刻初始化 extrapolator。因此现有
2D builder 可以作为平面室内 LiDAR-only 定位的候选入口；仍需验证相机/
雷达外参、逐点时间、地面与高度过滤及实际定位质量。这是 2D 位姿估计
候选，不是已经验收的无 IMU 三维 SLAM，也不证明其融合保存已接入探索。

## 原生导航的协作许可

探索为一次导航请求产生不可复用的身份和运动许可，NavigationTask 的
`SubmitGoalWithMotionPermit(goal, permit)` 只接受有非空 task_id 的
START/REPLAN。使用原生 NavigationGoal，不新增消息；普通控制命令继续
走 SubmitGoal，结果与取消使用同一 task_id。

该入口与普通 SubmitGoal 共享 typed admission 的并发序号、待准入结果
屏障和接受后身份发布规则。许可绑定到本次 native MotionDispatchGate，
在准入、服务等待、旧 worker/动作清理之后、tick 前和动作发送提交时
重新检查。第一次 false 或异常会对这次调用锁存拒绝，恢复回调返回值、
暂停/恢复、换用普通同身份重试或换一个重试回调都不能解除它。
新的调用必须重新完成准入与前一动作终态清理。

回调须有界、线程安全、非阻塞，不得重入任务控制或准入。查询不持有
native gate 或任务生命周期锁；串行替换/恢复期间可能持有任务控制锁。
运行中撤销通过真实 runner 清理、UUID 定向取消和 terminal drain 结束。
许可拒绝、取消 RPC 接受和动作终态是三个不同事件；这不是底盘停稳证明。
最后一个节点返回成功后也会核验许可，失效时不发布任务成功。
tick 前发现撤销时 runner 返回 canceled；动作节点已进入执行后发现撤销
可能返回 FAILURE，使任务终态为 failed。两条路径都必须定向取消并等待
动作终态，不能将节点失败强行重写为成功或清除已有 transport fault。

这是协作接口；v2.42 由 Scheduler 注册钩子把它接入探索父任务的运动所有权。

## Scheduler 的探索父子所有权

探索和普通导航都在领域准入期间申请 Scheduler 的根权限。
TaskServer 即使看到 NavigationTask 已 active 而跳过 RequestActivation，
普通 START/REPLAN 仍会经过该准入工厂。探索派发给同一个 NavigationTask
的请求携带子权限，保留探索根，不把该子请求当作另一个独占任务。
即使关闭全局 navigation-class 独占，探索与普通导航仍须互斥使用同一个
原生 NavigationTask 引擎。

跨根接管先不可逆撤销父子权限，再在 Scheduler 锁外取消任务，等待待准入
请求和原生 dispatcher/worker 清理。两秒内无法确认清理、取消异常或仍有
运动 fault 时，拒绝新接管并保留旧根屏障。Scheduler 的查询回调只读取
原子权限，不调用任务 getter；准入完成回调只更新计数。普通结果与取消
继续使用现有 automsgs task_id，不新增消息。

RequestActivation 的初始预约跨越 TaskServer Request/Submit 间隙；
reaper 不因原生任务暂时 idle 就释放它。领域工厂消耗预约并登记待准入。
回收在锁外核验真实领域清理，再核对同一根、版本和待准入数，防止旧快照
释放新工作。旧权限在恢复、再初始化及重启后仍保持撤销。暂停的探索会
撤销旧子请求，恢复后派发新的身份和子权限。

`NavigationTask` 与 `ExplorationTask` 都提供 `MotionDrained`，涵盖领域待准入、实际运行与所持
动作清理；导航还检查 runner 的 `IsRunning`，因为终态发布早于取消回调与树销毁。

- 父探索与 Scheduler 同时取消同一子导航时，重复取消返回不代表另一线程已清理。
- 版本化取消回调在锁外有界等待对应 worker 清理，不制造永久 fault。
- 其他旧插件仍只有 `TaskInterface` 的取消/生命周期契约，软件状态不能当底盘停稳回执。
- `TaskServer` 对已 active 的 `NavigationTask` 可能跳过 `RequestActivation`；普通导航仍过 Scheduler，
  探索子导航占着引擎时外部导航会被拒绝，或等父子权限退役后接管。

## 实际部署与独立地图评估

生产链按已有职责组装：RGB-D / LiDAR 原生输入提供采集时刻的定位与
有效观测；实际建图会话通过有限输入前缀返回独立融合回执；探索 owner
按真实覆盖与地图快照选择目标，使用 PlannerServer 的共享 Vista 图
提交路线；SanD 的样条统一调用 `common/math/bspline.hpp`，通过已有
NMPC/MPPI 和 automsgs `Path` / `TwistStamped` 完成跟踪。map 源码继续
保持不变，应用配置需要显式接通这些已有入口。

2026-11-18 的真实 autosim 结果目前只覆盖独立 RGB-D 环境启动及原生
消息传输，生产 Task/Planning/Control 应用也已编译。探索会话、实际
RGB-D 定位/地图融合保存、DeFM 条件 SanD 和执行安全供应者的完整组合
仍未验收。当前 SanD ONNX 是原始深度条件，不能据此声明已经适配 DeFM。

真值 OccupancyGrid 只进入离线 `scripts/compare_exploration_maps.py`。
它采用固定的起点连通真值自由域，分别比较算法地图的已知程度、正确
free 覆盖、错误占用及剩余未知区域；算法预测信息增益、目标到达或消息
数量不能替代真实覆盖。地图只比较已明确对齐的 frame、resolution 和
原点。具体报告、使用方式及验收缺口见
[原生探索验证](11_native_exploration_validation.md)。

原生构建与证据见 [检查方法](11_native_exploration_validation.md)。

## 小结

原生接入的验收不看接口是否存在，而看会话工厂、协作许可、父子所有权与部署平台是否逐条对上。七条所有权规则与五项核查边界缺一不可。

## 延伸阅读

- 任务总览：[多传感器室内探索任务](08_multisensor_exploration.md)
- 构建与证据：[探索原生构建与验证](11_native_exploration_validation.md)
- 平台装配：[RGB-D 探索平台的原生装配](17_native_rgbd_platform.md)
