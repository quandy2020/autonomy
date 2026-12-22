# 探索验证：v2.51–v2.76

v2.51 到 v2.76 的记录集中在定位应用、RGB-D 建图，以及 mapper 与 task_main 的平台接入。

(v2-51-2-57)=
## v2.51–v2.57：定位应用与真实 RGB-D 建图

定位依赖配置的实际失败来自 Argus ORB 私有依赖名称与消费者不一致。
第三方 CMake 原来创建 `atlas_orb_*` / `atlas::orb_*`，Argus 消费者要求
`argus_orb_*` / `argus::orb_*`，已在 Argus 的私有构建文件中统一。
父工程已经选定 OpenCV 5 时，Argus 不再重新查找另一套 OpenCV 4；
SpaceHero 使用 `/usr/local/lib/cmake/opencv5`。

修正后四个实际应用 `autonomy.task`、`autonomy.planning`、
`autonomy.control`、`autonomy.localization` 均完成构建与 `--help` 检查。
证据为 v2.52、v2.53 的 `-localization-applications.json` 及原始日志。
这没有修改 TaskServer、Task/Planning CMake 或 471 个 map 文件。

为隔离验证补齐原生定位 CLI、LocalizationOptions 和 AtlasBackend 的
七项输出话题转发；默认值保持已有 AtlasNode 的约定。全部复用已有
automsgs 类型。验证实例的传感器、算法输出和评估真值分别使用同一个
`/validation/exploration/v2_57_rgbd/` 前缀下的不同话题；Atlas 的 GT 输入、
GT 轨迹输出及动态 TF 发布显式关闭。

前三次实际启动分别暴露配置解析错误，原始失败记录仍保留：v2.54 的
主点 `320` 被 OpenCV 识别为 integer，而 Atlas 要求 real；v2.55 的
`Camera.fps: 10.0` 被识别为 real，而 Atlas 要求 integer；v2.56 缺少
即使关闭 GUI 仍必需的 `Viewer.*` 浮点字段。v2.57 配置测试使用真实
OpenCV FileStorage 验证这些类型，**4/4 通过**。

v2.57 随后使用真实 Habitat、17DRP5 场景和真实 `autonomy.localization`
运行 2500 步，640×480 RGB-D、10 Hz，关闭 LiDAR 与 IMU。相机内参来自
实际 CameraInfo，深度使用米单位 32FC1，安装高度从完整静态 TF 链得到
0.21 m。收到 RGB、depth、CameraInfo 各 500 条；Atlas 发布估计里程计
498 条、轨迹 249 条、算法占用栅格 50 条，最终算法图含 3073 个已知
格子；程序退出码为 0，运行约 54 秒。

源清单和受保护文件在运行前后均通过摘要检查。原始记录未随仓库提交，正文保留的只有结论与计数。
启动与退出记录原为 `-attempt.json`，标定测试记录原为
`-rgbd-calibration-tests.json`，两者同样不可点。这些是实际运行证据，不再仅由源码推测
Atlas 是否能够产生算法地图。

这次没有创建速度发布者，起止真值位姿都为 (-4, 1, 0)。因此它验证的是
静止 RGB-D 跟踪与建图入口，**没有启动自主探索任务**。算法地图的
`frame_id=atlas_optical_map`，原点四元数为绕 X 轴旋转 90 度，对应 XZ
投影；真值图为 `map` 中的 XY 投影。二者不能改 frame_id 后直接比较。

(tool-explicit-projection)=
## 显式离线投影

`scripts/project_exploration_grid.py` 使用已有 automsgs
`TransformStamped`，将原算法图的栅格原点姿态与显式世界变换组合，然后
投影到评价栅格。目标图只提供尺寸、分辨率和原点；目标占用值不参与
算法格子的分类，也不拟合地图以提高得分。原始输入和变换摘要全部保留，
输出是新的 `.pb` 文件，没有发布者或控制接口。

每个目标格子在源栅格中的完整反投影包围盒必须全部已知；盒内任何未知
或地图外部使结果继续未知，其余取最大占用概率。该保守规则在旋转时
可能包含额外源格子，会降低自由覆盖率；不能解释为精确面积积分。
倾斜平面拒绝投影。平行平面的高度不一致时，必须显式设置
`--allow-parallel-plane-projection`，记录原高度差；这仅是二维评价约定，
不制造地面测量或三维净空。原来的 `compare_exploration_maps.py` 默认
仍拒绝未对齐、旋转或不同分辨率的输入。

v2.59 在 SpaceHero 中使用真实生成的 automsgs 执行投影回归 **7/7**、
既有比较回归 **11/11**，均通过。v2.58 首次回归中，一项旧测试因错误
提示缺少兼容的 `normalized grid` 文本而失败；v2.59 恢复该文本，没有
改变指标或投影规则。两次结果和原始日志均保留。

v2.60 补充投影输出写入失败的 CLI 回归：目标目录不可写时仍生成明确的
失败报告，`projected=false`，保留原始文件，不因状态字段缺失而再次异常。

随后对 v2.57 的真实静止记录执行离线比较。固定变换来自初始 GT 底盘
位姿、实际静态相机安装变换及第一份算法相机位姿，未利用占用格子拟合。
第一份 GT 与第一份估计相差 0.180555344 秒，因此报告明确记录
`stationary_initial_pose_assumption=true`，未声称严格同步的移动轨迹
关联。安装链为 `base_footprint→base_link→camera_link→camera_optical_frame`，
平行投影的高度差为 0.21 m。真值只在离线评价器中读取。

真值图为 327×165、0.05 m。采用显式 0.25 m 圆形 footprint 后，起点
连通的二维自由评价域为 6449 个格子、约 16.12 m²。原算法图的 3073 个
已知格子经过保守投影，在完整真值格网上留下 1658 个已知格子；评价域中
329 个已知、125 个确认自由，分别对应 **5.10% 已知覆盖**与
**1.94% 正确自由覆盖**。这只是起始观测，不能代表探索终态。
评价域中还有 204 个格子被算法判为占用；全图有 12 个真值占用格子被判
为自由。地图判断差异也需结合二维投影约定与后续移动观测分析，不能由
这份分数推导控制安全已经通过。

原始变换、投影图、投影报告、比较报告与变换来源记录均未随仓库提交，
执行程序与源码摘要校验同理；下文保留的只有结论与计数。
报告保留 `exploration_task_started=false`、`exploration_accepted=false`
及 `algorithm_map_is_measured_coverage_ledger=false`：当前比较的是 Atlas
占用图，尚未获得探索任务的实测覆盖账本。

完整探索的主要接入仍未完成：实际 `task_main.cpp` 没有安装
`ConfigureNativeExploration` 的定位与建图供应者；MappingPipeline 的
`Flush`、快照和计数尚未与探索消费者的有限观测前缀及实际保存建立
版本对应；普通 PolicyPipeline 尚未接入严格执行状态机。另一个限制是
当前 SanD 图接收原始深度，没有经过验证的 DeFM token 条件权重。
不能通过消息计数、图像复制、模型重命名或测试回执填平这些接口。

Scheduler 已安装版本化导航结果、取消和 movement admission 回调。
TaskServer 的兼容 `SetNavigationProbe` 是空操作，不会覆盖这些回调；
无需再次安装或修改受保护 TaskServer。

(v2-61-2-64)=
## v2.61–v2.64：原生延迟定位、精确采集时间和定位缓存

v2.61 给 NativeObservationSource 增加了显式启用的有界关联等待。
RGB-D 和 LiDAR 独立保留原始消息、时间和标定；超时、消息/字节容量溢出
分别保留原始拒绝序号。shutdown 唤醒关联线程，并由 ReaderRetirement
完成 Reader 关闭和线程 join。SpaceHero 中原生回归 35/35 通过；其中
原生观测源增加延迟采集、FIFO 序号、两源隔离、有效期、关闭和最后引用
释放等真实 Reader/Writer 用例。它们的定位 authority 是明确的受控测试
依赖，不能代替真实视觉跟踪验证。

v2.62 添加实际 Atlas `DiagnosticArray` 状态输出。四个实际应用
`autonomy.task`、`autonomy.planning`、`autonomy.control`、
`autonomy.localization` 完成编译和 CLI 检查。第一次运行误导入旧安装
目录的空 autolink Python 包，在创建真实传输前失败；记录保留该失败。
修正为当前 build/python 下的实际 `_core` 后，真实 Habitat + Atlas 运行
通过，但只有 279 组健康状态与位姿关联。检查原始 Protobuf Header 发现
ImageFrame 的 double epoch 时间重编码产生数百纳秒差异，不能用该差异
判断不同测量，也不能放宽为最新位姿匹配。

v2.63 的 MessageAdapter 保留原始输入整数秒/纳秒，写入 Odometry 顶层、
嵌套位姿和 Path Header。Atlas 状态也使用同一原始输入时间。内部 ORB
跟踪继续使用 double；消息身份不再经过该 double 重建。新增原生桥接
测试验证大 epoch 时间、两个 double 重合的原始整数时间、秒边界，以及
坐标变化时旧路径/位姿失效；链接实际 atlas_automsgs_bridge，测试通过。

随后重新运行实际 Habitat、17DRP5 场景和 RGB-D-only Atlas：640×480、
10 Hz、2500 steps。收到 RGB、depth、CameraInfo 各 500 条，Atlas
Odometry 和定位状态各 498 条、Path 249 条、算法 OccupancyGrid 50 条。
**498 组原始深度、健康状态、估计位姿的整数 Header 时间完全一致**；
没有因 double 时间重编码产生的假降级。地图包含 3073 个已知格子，
Atlas 退出码为零，用时约 54.98 秒，GT 输入保持关闭。

该次验证仍为静止定位建图，没有启动探索、发送运动或产生实测探索覆盖
账本。证据为 `2026-11-18-v2.63-rgbd-acquisition-attempt.json`；
原始记录位于 `2026-11-18-v2.63-rgbd-acquisition-recording/recording/`。
26 个记录文件已逐一按摘要验证，见同版本 `-export.json`。v2.59 的
起始地图比较没有因此升级为完整探索结果。

v2.64 的 `NativeAtlasLocalization` 为平台提供原生定位 lookup：两个
半消息只有按整数时间、帧和实际后端身份配齐后才能成为证明。世界对齐
须由平台显式提供，并锚定当前健康估计位姿；相机和底盘位姿由实际安装
变换组合。后端重启或坐标变化撤销旧对齐，不能复用旧消费者 map epoch。
错误源/帧、非对应采集时间、过期证明、矛盾消息和模糊 double 查询均拒绝。
原生回归 **36/36** 通过，记录为同版本 `-validation.json` 和原始日志。

这些改动已同步到远端对应目录；471 个 `autonomy/map` 文件、TaskServer
及用户 Task/Planning CMake 摘要保持一致。完整目标仍未通过：实际
`task_main` 平台装配、指定观测的真实融合与保存凭据、移动探索任务及
GT 对实测覆盖账本比较仍需继续完成；DeFM token 条件 SanD 权重也未
建立真实验证。不能以定位状态、原生回归或静止占用图替代这些验收项。

(v2-65-2-69)=
## v2.65–v2.69：实际 mapper 和 task_main 平台接入

NativeObservationMapper 已复用现有 GroundClassifier、OccupancyGridMap、
ESDF、Raycast 与 grid_map。真实 packet processor 在任务 owner 执行，
并保留原生配置版本；旧版本输入不能被重新绑定到新的 mapper。
mapper 为 task generation/sensor ordinal 建立实际连续融合前缀，保存
实际 OccupancyGrid 和 GridMap，并在文件/目录同步成功后才返回保存成功。
缺失输入、取消、未知高度和实际落盘的原生回归已通过。

首次 mapper 回归发现 MapReader 不接受未知高度 NaN。已修复为未知或
占用格子允许缺失高度，free 格子仍要求完整有效高度证据。NaN 对 NaN
的比较不再制造持续几何变化；完整快照的 unknown 可以撤销旧 free，
滚动窗口的历史保留默认行为继续保留。v2.65 高度契约回归 37/37 通过。

v2.66 将 NativeRgbdPlatform 接入实际 task_main，提供真实标定文件、
Atlas 健康定位、底盘导航坐标、mapper 与原生 Session 工厂；可嵌入
现有 PlannerServer，由其 Vista 插件读取相同不可变地图。实际应用
完成编译及 CLI 检查，新增入口为 `--native_rgbd_config`。
代码、配置与数据流说明见本目录 `17_native_rgbd_platform.md`。

v2.67 真实运行中，315 条底盘位姿输出已接通，但没有融合地图输出。
源码核对发现 RGB-D 每个有效像素都会生成射线，640×480 的输入可能
超过 mapper 的 100000 射线预算；因此不是“没有相机位姿”。首次 TF
等待日志也不能据此认定整个启动死锁。

v2.68 增加明确的几何射线采样策略。默认原生通用输入步长为 1；RGB-D
平台配置步长 4，完整深度和实际有效比例继续保留。新的采样回归和全部
37 项原生测试通过，真实运行收到 338 条校准底盘 Odometry、307 条
实际融合 OccupancyGrid，Atlas 位姿/状态各 499 条。

原生 START 在 `/autonomy/task/exploration/goal` 被实际接收并接受，
真正的 ExplorationSession 已启动：容器自身 INFO 日志记录
`NATIVE_EXPLORATION_SESSION session_id=1 generation=1`。初始验证器只
读取 stderr 捕获文件，漏掉独立 INFO 文件，因此它原始报告中的
`exploration_task_started=false` 保留原样。独立确认及原始 INFO 日志
位于 `2026-11-18-v2.68-native-task-session-evidence.json` 与同版本
`-info.log`，不能修改旧报告来伪装原始检查已经通过。

该次探索终态为 FAILED，原因是观测丢失需要重新测量和整域确认。
不能降低消费者的融合/覆盖条件来通过验收。GT 起止位置均为 (-4, 1)，
该次运行没有证明移动探索。当前仍未完成实际控制接入与覆盖账本比较。

v2.69 给原生源补充实际拒绝类别，并让先到的有效深度在显式有界关联
队列中等待实际 CameraInfo 回调，减少启动顺序制造的缺口。新的首次
标定等待回归和全部 37 项原生测试通过。实际验证器同时保存 INFO 到
本次独立 task 日志，继续检查真实 Session 与下一步具体丢失原因。

全过程保留 471 个 map 文件、TaskServer 及用户 Task/Planning CMake。
后续必需验收仍包括移动、真实执行许可/停止状态、SanD 的 DeFM 条件
权重、实测覆盖地图、GT 比较以及完整探索/返回/保存结果。

v2.69 随后重跑真实 autosim + Atlas + autonomy.task 接入检查，通过了
实际平台和 Session 启动：335 条底盘位姿、309 条融合地图，Atlas
位姿/健康状态各 499 条。原生 START 已接受，独立 task 日志直接包含
真实 Session 启动记录。`native_platform_verified=true` 和启动检查通过
只说明生产接入有实际数据；终态反馈仍为 FAILED，原因是
`unresolved regions cannot be declared complete`。该次日志未记录新的
输入丢失掩码，进入了尚未解决区域的处理，不能把终态改成完成。

原始记录位于 `2026-11-18-v2.69-native-task-recording/`，逐文件校验记录
为同版本 `-export.json`。这一步没有提供成功移动、完整覆盖、返回或
最终保存的验收结果。接下来的主要工作是实际局部控制/安全状态接入，
并让观察与导航行为真正解决这些区域，然后再评估实测覆盖账本。

(v2-70-2-76)=
## v2.70–v2.76：原有控制服务接入与误完成修复

ControllerServer 增加 NativeControllerIO，使用实际校准 Odometry 和
独立命令校验/写入回调。原生模式不订阅全局 odom/map 或默认未配置的
感知通道，也不向全局 cmd_vel 回退。NativeRgbdPlatform 可加载已有
ControllerOptions JSON，在同一个实际共享 Costmap 上装配原有
PolicyController、SanD 和 MPPI/NMPC。命令仍为 automsgs TwistStamped，
样条仍复用 common/math。独立命令出口采用实际地图的 footprint、
高度、状态年龄和停止余量校验；它不替代严格三维参考与基座停止回执。
代码/配置与实际边界见 Control/controller 的原生探索 IO 文档。

真实运行先后发现并记录了三项接入问题：评估器与 autosim 同 Node 的
cmd_vel Reader 注册冲突；MPPI model_dt 与 10 Hz 控制周期不匹配；
共享 Costmap 在构造时选择半径模式，而 critic 配置要求 footprint。
已分别使用独立评估 Node、0.1 秒 rollout 步长，以及构造时写入原生
Point2D footprint 修复。实际机器人包络通过已有 footprint API 生成；
没有修改任何受保护 map 源码。

v2.75 的实际 autosim、Atlas、PlannerServer、ControllerServer 和
ExplorationSession 已一起启动，控制器为原有 PolicyController +
MPPI，加载现有 SanD ONNX（仍以原始深度为条件）。原生 START 已接受。
原始 41 个记录文件导出并按摘要验证，见同版本 `-export.json` 和
`-recording/`。该次**没有非零速度命令**，但任务反馈为 SUCCEEDED。
这不是完整探索成功，而是发现了完成判据的问题：全 unknown/occupied
导航域没有 frontier，空候选遍历可能让条件被真空满足。

v2.76 修复 owner 完成确认：机器人所在的导航格未被确认 free 时，
域仍为 unresolved，不能通过空候选遍历声明完成。新增回归使用真实
Session、未知/占用地图、持续新观测及已同步输入前缀，确认不会产生
完成或最终保存请求。这是完成确认的必要条件补充，并不证明已探索
所有区域。v2.76 随后真实运行保持平台/Session 正常，终态为 FAILED，
原因是 `unresolved regions cannot be declared complete`，仍无非零命令。

还修复了停止消息的原生字段存在性：普通零速度创建和拒绝后的零速度
回退现在包含显式 Twist payload，使实际出口不再把合法零命令当作
缺失 payload。传输接受零命令仍不是物理停止证明。

38 项原生回归在完成判据修复后通过。显式停止 payload 的回归运行中，
37 项通过，路由服务与实际仿真共用 `/get_plan` 时失败；待实际应用
全部退出后，该测试串行复测通过，见 `v2.76-route-service-serial-check`。
后续实际运行与使用固定原生服务的测试需要串行，防止端点竞争。

完整目标保持未验收：当前控制服务完成真实装配，但尚未执行移动导航，
不能声称 SanD 推理或 MPPI 闭环运动已成功。还需解决 RGB-D 导航域/
可执行视点、严格执行许可与停止、真实移动、实测覆盖账本和 GT 比较。
现有 SanD 权重不满足 DeFM token 条件接口，这一模型义务仍需真实权重
和验证，不能用接入测试或原始深度模型代替。

## 小结

这一段说明平台怎么从「能跑」走到「接进实际进程」：先定位与建图，再把 mapper 与 task_main 接上，
最后修掉控制服务的误完成判定。

## 延伸阅读

- 索引与读法：[探索原生构建与验证](11_native_exploration_validation.md)
- 控制侧：[SanD 的物理时间轨迹与执行安全](../09_Control/controller/08_sand_execution_safety.md)
- 下一段：[v2.77–v2.124 的验证记录](15_native_validation_v277_v2124.md)
