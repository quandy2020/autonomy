# 探索验证：v2.44–v2.50

v2.44 到 v2.50 的记录把 Vista 路线、Session 工厂、DeFM 特征、控制器准入与真实 autosim 启动逐一接上，末尾附离线真值比较工具。

## v2.44：共享 Vista 图的原生路线服务

探索客户端使用已有 automsgs `GetPlan` 服务访问 PlannerServer 的实际
`FarPlanner`，服务在同一地图/图快照中返回路径与证据。请求携带独立 token，
回复保留 frame、map epoch、geometry revision、LiDAR/RGB-D 各自的观测前缀、
恢复基线与世代。精确起点不进行普通导航的占用起点吸附；`NO_ROUTE` 与通信、
协议错误区分，任何全局路径都不携带执行安全许可。

新增原生测试包含实际 PlannerServer、`posix_spawn` 创建的独立客户端进程、
错误 token/状态/证据/几何、超时/取消及迟到回复退役。首次 build 因使用
Client 的私有 `IsInit()` 失败；改用公开幂等 `Init()` 后 build 成功，首轮
CTest 31/33 通过，8.51 秒，仍有旧 map epoch 返回码与跨进程测试失败。
这些失败日志保留在 `2026-11-18-v2.44-route-validation*` 和
`2026-11-18-v2.44-route-repaired-validation*`，没有覆盖或删除测试。

跨进程失败的 GDB 栈显示历史消息发送任务在发送器析构后继续读取其
`RoleAttributes`。修复后的 `HybridTransmitter::ThreadFunc` 是静态函数，
异步任务持有专用通道属性、预先选定的传输模式、缓存消息及共享 participant；
任务不再捕获原发送器的裸 `this`。旧地图 epoch 保留原生 `PLANNER_TF_ERROR`
语义，观测前缀冲突单独返回取消。

发送器修复后的原生重建成功，但 `lifetime-validation.json` 仍为 32/33，
8.95 秒；增加客户端回调世代与同请求重传后的 `retry-validation.json`
为 32/33，8.84 秒。两轮失败都在路线服务测试，均为 SIGSEGV。后续真实
core 栈定位到 `HybridReceiver::ThreadFunc` 的历史消息监听器：它引用
函数栈上的到达标志和接收器裸指针。详细证据保存为
`2026-11-18-v2.44-route-crash-retry-segv-core-gdb.log`；诊断日志、其他
可取得的 GDB 记录和缺失日志状态见 `route-crash-evidence.json`。大 core
保留在远端，没有作为源码或文档同步。

接收器修复使用基类 `Receiver::CallbackState` 保存原始身份和回调。
普通 SHM、进程内、RTPS 监听器复制拥有该状态的适配器，不捕获接收器
裸指针。历史线程是静态函数，持有专用通道、预先选定的模式、转发状态
和共享原子到达标志；接收器析构关闭入口，等待已进入的回调退出，再
撤销监听器。历史线程用 `USleep` 短轮询观察关闭状态，保留原有静默
一秒后结束的行为，不占用协程 worker 做阻塞等待。

新增测试通过真实 SHM 历史通道进入受控阻塞的回调，验证并发接收器
析构不能提前返回，释放回调后可以退出，已复制监听器和晚到消息不会
重新调用业务层。Client/Service 分别验证真实 response callback 和服务
worker 退役后重新初始化。首次接收器重建在分发器回调参数适配上失败，
记录于 `route-receiver-validation.json` 和 build 日志；随后补齐原生
两参数分发器与三参数接收监听器之间的适配，完整重建继续进行。

参数适配后的 configure/build 成功，CTest 为 32/33，12.66 秒：新增
历史端点夹具没有填入 `host_ip`，被实际 SHM 分发器过滤。补齐真实主机
属性后，单项测试通过历史接收退役、跨进程共享图、协议校验、超时取消、
同请求重传和 Client 退役，随后暴露 Service 过早退出拓扑的问题。
失败记录为 `route-history-endpoint-target.json` 及原始日志。

Service 现在先关闭回调入口、清理尚未执行的队列，唤醒并等待实际 worker
退出，再退出拓扑和释放 transport。这样已进入的 worker 发送回复时，
客户端的匹配监听器仍然存在。测试保留真实请求回复和重新初始化断言，
没有改成仅检查线程退出。

服务退役头文件触发依赖重建，首次单项脚本因等待预算不足返回 124；
构建仍在容器内继续，未同时启动第二份构建。确认原构建退出后重新
执行实际目标，build 返回 0，路线服务单项连续三次通过，耗时分别为
1.70、1.76、1.71 秒，总计 5.17 秒。记录为
`route-service-drain-recovered-target.json` 和对应 build/tests 日志。

2026 年 11 月 18 日，最终真实 SpaceHero configure、三个原生库及全部
33 个选定测试目标 build 均返回 0，CTest **33/33 通过，耗时 9.23 秒**。
结果为 `2026-11-18-v2.44-route-final-validation.json` 及其 configure/build/
tests 日志。验证前后完整源码清单匹配，全部 471 个 map 文件和 TaskServer
保持原样；用户 Task/Planning CMake 的当前修改保留，没有进入同步写集。

此次通过覆盖原生路线传输与回调退役、行为树和探索状态、增量图、公共
样条缓存与物理时间轨迹，以及既有 NMPC/MPPI 的原生跟踪器。原生路线
单项另有三次连续通过记录；失败和修复日志全部保留在同一 v2.44 前缀下。

应用的真实 Session factory、定位/地图融合回执、DeFM 权重推理及底盘
平滑性验收仍需独立接入。样条求值、导数和起始边界控制点始终调用
`common/math/bspline.hpp`，没有新增控制模块的样条数学实现。33 项通过
不能代替真实 SLAM 融合、训练模型性能或机器人 Twist jerk 的验收。

最终源码复核还将历史接收测试的退出清理注册移到第一次传输和等待之前，
异常退出时先释放回调屏障，再销毁接收器；退役线程引用的原子状态同样
保留到 join 完成。该夹具修正后的实际 configure/build/CTest 再次全部
通过：**33/33，9.21 秒**。当前最终源码对应
`2026-11-18-v2.44-route-cleanup-validation.json` 及三份原始日志，
生产修复与上述三次路线服务连续验证一致。

(v2-45)=
## 原生 Session 工厂：v2.45

新增 `native_session_factory.hpp/.cpp` 将真实 task Node、原生观测源、共享
路线客户端、覆盖策略与目标位姿适配器组装为未启动的 BT Session。静态配置
在安装前校验；源配置和工厂原子替换。实际 CameraInfo 与覆盖模型内参、
定位证明与安装外参不一致时拒绝输入。

新增 `autonomy.exploration.native_session_factory` 使用真实 Task owner、
autolink Reader/Writer、generated automsgs 和 PlannerServer，检查非法配置
不部分安装、标定不一致、缺少融合/保存操作时的失败清理，以及三种传感器
模式的 owner 工厂与共享图。定位和建图回调为受控测试依赖，刻意不给融合
和落盘完成回执，不能据此声明真实 SLAM 或整机探索成功。

本节新增代码在实际 SpaceHero 中执行 configure/build/CTest，阶段结果与原始
日志按各次运行单独保留。既有 map、TaskServer 和用户 Task/Planning CMake
继续保持在保护集合内。公共样条求值、导数与起点约束仍复用
`common/math/bspline.hpp`，完整 automsgs Path 交给既有 NMPC/MPPI。

首轮 SpaceHero configure/build 成功，CTest 为 **33/34，14.71 秒**。
配置原子性、标定拒绝和缺少融合/保存接口后的 owner 清理均通过；三模式
夹具错误地要求 START 后立即产生融合屏障。实际 `BeginRefresh` 属于收尾/
保存路径，正常启动不会无条件请求该屏障。夹具改为先等待真实 post-START
观测使选定模式就绪，再推进受控单调时钟触发明确的任务预算退出，核验
真实融合请求、PartialBudget 结果及融合回执缺失时尚未发起保存。
原始失败记录保留在 `2026-11-18-v2.45-native-factory-validation.json` 和
对应 tests 日志中。生产行为没有为该夹具改动。

第二轮 configure/build 成功，CTest **33/34，15.41 秒**；就绪断言发现
测试源已接收，Session 的 accepted/processed 输入前缀也已推进，但当前
定位支持仍为空。原生单项诊断保存在 `native-factory-diagnostic-target`
记录中：夹具重复发送 3.25 秒采集帧，早于 3.4 秒的 Session 启动种子。
`RecordPacketPose` 正确地只将较早位姿写入历史，不用它确认当前定位。
夹具改为在每次发送时使用受控实际采集时间，保留原生消息时间戳和
启动后实际观测要求。未放宽健康阈值、定位证明或完成判据。

采集时间修正后的原生单项通过，耗时 **2.54 秒**，记录为
`2026-11-18-v2.45-native-factory-acquisition-target.json`。随后完整 SpaceHero
configure、Planning/Task/Control 原生库及所有选定测试目标 build 返回 0；
CTest **34/34 通过，耗时 10.83 秒**。结果为
`2026-11-18-v2.45-native-factory-final-validation.json` 及对应 configure/build/
tests 原始日志。CTest 注册和选择已逐项核验，包含新增工厂测试。

验证覆盖三种模式的实际订阅与 owner 组装、配置原子性、相机/安装标定
拒绝、缺少实际融合/保存接口后的清理、预算退出时的融合屏障，及既有
增量图、BT、共享样条、NMPC/MPPI 回归。验证前后全部 471 个 map 文件
和 TaskServer 保持原样，用户 Task/Planning CMake 不进入同步写集。
真实定位、地图融合/保存供应者、DeFM 权重推理、SanD 模型三模式训练
和实机平滑性验收仍需分别完成，34 项通过不代表整机探索任务完成。

(v2-47)=
## v2.47：真实 DeFM 与原生 RAW 特征接口

新增 `autonomy.perception.defm_encoder` 使用官方 ViT-S/14 权重导出的真实
模型和独立 Torch fixture，覆盖共享编码、原生深度字节布局、有限采集期限、
静态 token 轴、RAW 输入和过期零填充拒绝。模型及 fixture 缺失会失败。

完整 `480x640 -> 224x224` 相机实例的本地 ONNX/Torch parity 已通过，
normalized_depth、patch_tokens、global_feature 最大绝对误差分别为
`3.0934811e-5`、`6.9141388e-5`、`1.1444092e-5`。官方单图和 batch
预处理的最大绝对误差单独记录为 `2.3841127e-5`，不替换任何官方预处理。
实际权重哈希与图形状保存在 `2026-11-18-v2.47-defm-model-manifest.json`。

首轮 SpaceHero configure/build 成功，CTest 为 **34/35，10.86 秒**。
新增 DeFM 测试在模型推理前失败：原生构建缓存中 `BUILD_ONNXRUNTIME=OFF`，
`common::network::Engine` 报告没有编入推理后端并拒绝 `backend_id="onnx"`。
这次记录保存在 `2026-11-18-v2.47-defm-native-validation.json` 与对应日志，
不能将此前 34/34 当作新增模型验证已通过。

修复使用既有 ONNX 后端，没有增加测试替身。验证脚本显式传入
`BUILD_ONNXRUNTIME=ON` 和 `OnnxRuntime_ROOT`；测试 CMake 检查实际公共库
的 `AUTONOMY_HAS_ONNXRUNTIME`，后端缺失时提前失败。脚本要求
`--defm-model` / `--defm-fixture` 容器绝对路径，以及真实导出清单
`--defm-manifest` 和 C++ SDK 根目录 `--onnxruntime-root`。

容器临时 SDK 使用 Microsoft.ML.OnnxRuntime 1.23.2 官方 NuGet 包中的
Linux x64 库与 C++ 头文件。包摘要、NuGet SHA-512 元数据一致性及实际解包
文件 SHA-256 记录在 `2026-11-18-v2.47-defm-onnxruntime-sdk.json`；这是下载
内容与同源元数据的核验，不声称独立发布签名验证。临时目录不构成生产安装。

启用后端后，真实 DeFM 测试通过，耗时 **0.60 秒**；该时间包含测试场景和
多次推理，不是单帧实时性指标。本轮完整 CTest 为 **34/35，16.40 秒**：
跨进程 `autonomy.planning.native_route_service` 在五秒的发现期限内没有得到
有效服务证据。失败记录保存在 `2026-11-18-v2.47-defm-onnx-validation.json`
及对应原始日志。没有放宽生产期限或将超时判为几何不可达。

同一源码的路线测试独立连续三次通过，原始 CTest 日志和记录为
`2026-11-18-v2.47-defm-route-discovery-repeat.log/.json`。这是重现检查，
并未确定先前发现超时的根因，不能声称已修复该偶发问题。

随后最终完整 SpaceHero configure、原生库及所有测试目标 build 均返回 0，
CTest **35/35 通过，11.29 秒**，包括真实 DeFM、共享样条、已有 NMPC/MPPI、
BT、探索和增量可见性图。记录为
`2026-11-18-v2.47-defm-onnx-final-validation.json` 及对应三份原始日志。
模型与 fixture 在测试前后摘要一致，测试注册/筛选覆盖全部 35 项。
全部 471 个 map 文件、TaskServer 及用户 Task/Planning CMake 保留。

DeFM 原生入口不改 map / TaskServer，不改用户 Task / Planning CMake。
公共样条、既有 NMPC/MPPI 和 automsgs 继续复用。实际编码器及接口通过
仍不等于 SanD 适配训练、四帧时序对齐、真实 SLAM 或实机探索完成。

(v2-48)=
## v2.48：原生控制器消费准入参考

`TrajectoryTracker::TickWithController` 复用原轨迹准入、底盘授权、停稳回执
与 C2 切换状态机，在这些门控通过后调用已有 NMPC/MPPI。原生控制器只
填写现有内部 `TrackingCommand` 的前向速度和 yaw rate，其余身份和绝对
期限不可修改。随后仍检查标定轮速/加速度/jerk 的必要过渡界，以及独立
实际指令、地面和停车扫掠回执。原生失败、异常或超时锁存停止请求，不
回退原有 `Tick` 公式恢复运动。

`BuildAdmittedPlannerPath` 通过 `TimedBSpline/common/math` 保留原准入
参考的非均匀结点、绝对 XYZ、yaw、执行帧和采样时间。原生 API 继续
使用已有 Path、PoseStamped 和 TwistStamped；没有新增 automsgs 消息。
私有准入实例及轨迹/地图/租约证据期限不随缓存或求解续期。

默认求解预算 20 ms、独立校验预算 5 ms，指令原绝对窗口保持 40 ms。
路径设置计入求解时间，未使用的求解预算不延长校验预算。求解和校验后
分别复查反馈新鲜度、时钟与所有权。新的实际 NMPC/MPPI 测试使用受控
采集 epoch 加真实 steady-clock 工作耗时，不冻结求解期间的时间。
实测采集时间转换为纳秒时向下取整，不放宽未来反馈拒绝。

本地旧构建首先失败，未进入 CTest：其 glob 纳入真实 DeFM 编码器后，
Opt 独立工程缺少原生 `common/network/backend/engine.hpp`。记录保留在
`2026-11-18-v2.48-admitted-controller-local-validation.json` 和 build 日志。
没有使用网络或消息替身掩盖这个环境缺口，后续检查使用真实 SpaceHero。

首轮 SpaceHero configure/build 成功，CTest 为 **34/35，11.40 秒**。
严格跟踪器测试通过，实际 NMPC 原生准入场景通过；MPPI 场景产生倒车
候选，被声明禁止倒车的准入底盘正确拒绝。该夹具尚未给 MPPI 配置前进
下限。原始失败保留在
`2026-11-18-v2.48-admitted-controller-native-validation.json` 及三个日志。

代码核对进一步发现已有 MPPI 的 `vx_min` 用零值判断“未设置”，不能
表达明确的前进下限零值。修复保持字段编号 8，以 optional presence
区分省略和显式零值：省略仍取原 -0.35 m/s 默认值，非零设置保持原
语义。测试显式设置 `vx_min: 0`，并检查配置序列化后仍保留零值 presence。
没有通过扩大底盘倒车许可或放宽执行门控让测试通过。

MPPI 在既有 Savitzky-Golay 滤波后重新施加既有速度、加速度和运动模型
约束，历史保存约束后的实际指令。测试使用 32 步实际预测序列，覆盖
超过 20 步才启用的原生滤波路径；不是用短序列跳过滤波。此项边界检查
不证明连续执行 jerk，也不代替滤波后实际指令的独立几何验证。

修复后的 SpaceHero configure、原生库及全部选定测试目标 build 均返回 0；
CTest **35/35 通过，12.68 秒**。测试注册与筛选覆盖全部 35 项，实际
DeFM 模型/fixture 在验证前后摘要一致。结果保存在
`2026-11-18-v2.48-admitted-controller-final-validation.json` 及对应三个
原始日志。实际原生控制测试耗时 0.12 秒，包含多个场景，不能作为单周期
求解延迟指标。全部 471 个 map 文件、TaskServer 与用户 Task/Planning
CMake 保留。

普通 PolicyPipeline 仍使用几何 Path 入口，尚未组装严格状态机。
独立实际指令扫掠的生产供应者、底盘停稳权威、看门狗、真实 SLAM 与地图
融合/保存仍需由部署应用接通。准入测试中的指令扫掠和底盘回执为受控
依赖；原生求解夹具明确采用宽轮动态界，不代表实机标定或执行验收。

(v2-49-2-50)=
## v2.49–v2.50：真实 autosim 启动与生产应用验证

2026-11-18，在 SpaceHero 内用真实 Habitat、17DRP5 场景 GLB 和现有
`autosim.runtime.runner.Runner` 运行了独立 350-step RGB-D 启动验证。
GPU 为 RTX 4090 D；RGB-D 配置 320×240、10 Hz，关闭 LiDAR、IMU 和
语义相机。所有输入、真值及 cmd_vel 话题都位于
`/validation/exploration/v2_49_rgbd/`，使用独立实例锁，验证程序没有发送
运动指令，保留原有用户 autosim 实例。

收到 RGB、depth、CameraInfo 各 70 帧，真值 OccupancyGrid 7 帧，
真值 PoseStamped、odom、clock 各 350 条，所有必需流至少重复发布两次。
原始启动尝试保存在 `2026-11-18-v2.49-autosim-startup-attempt.json`；
首次原生消息及 report 已按原摘要逐一验证并导出到
`docs/validation/2026-11-18-v2.50-autosim-recording/`。
真值仅为独立评估输入，不能作为算法地图或融合屏障的替代。

新增 `scripts/validate_native_applications.py` 使用现有 SpaceHero CMake
cache 构建真实 `autonomy.task`、`autonomy.planning`、`autonomy.control`
应用目标，并逐个检查 `--help`。本次应用 build 和三次 CLI 均返回 0；
记录为 `2026-11-18-v2.50-native-applications.json` 及四份原始日志。
这项结果补充此前的库/CTest 验证，没有启动共享 TaskServer 端点。
构建前后验证同步源码清单以及全部 471 个受保护 map 文件和 TaskServer。

截至 v2.50 尚未启动完整自主探索任务，也没有取得真实算法覆盖地图。
实际 `task_main.cpp` 仍只 Configure/Start TaskServer，未调用
`ConfigureNativeExploration` 安装平台定位与会话建图供应者。
在该次验证时，容器 build/bin 下也没有 `autonomy.localization` 应用产物。
既有 Atlas 源码有 RGB-D/稠密地图入口，但源码存在不能代替实际运行证据。
因此本次报告显式保留 `exploration_task_started=false` 和
`coverage_comparison_performed=false`，不得把启动或应用编译当作探索成功。

真实模型接口另存 `2026-11-18-v2.50-autosim-model-interfaces.json`。
SanD 模型文件实际存在，但其条件是四帧原始深度；当前 DeFM 导出图接收
480×640 深度并输出 tokens。启动验证的 320×240 也不是该图的静态
输入尺寸。完整运行需采用实际匹配的采集/标定与模型配置，并取得经过
验证的 DeFM 条件 SanD 模型；本次没有用重命名或 reshape 替代适配。

(tool-offline-gt)=
## 离线真值与算法覆盖地图比较工具

新增 `scripts/compare_exploration_maps.py` 直接读取已有 automsgs
`OccupancyGrid` 和 `PoseStamped` 的序列化 `.pb`，不定义新消息。
它在导航闭环之外运行，没有发布者，不给算法提供真值。

评价域固定为真值中起点连通的二维自由栅格，先按配置的圆形机器人
footprint 排除净空不足区域，再作八邻接搜索并禁止斜向穿越阻塞角。
真值未知、中间概率栅格和地图外部不计为可达自由空间。
算法图缺失的范围继续作为未知，不能通过缩小算法图改变分母。
该域只是明确的静态二维评价模型，不证明三维可通行或动态环境可达性。

两图必须已处于同一 frame、相同 resolution 和对齐的栅格原点。
支持整数栅格偏移和不同范围；不同 frame、不同 resolution、旋转原点
或非整数原点偏移均拒绝，要求在评估之前明确完成对齐或重采样。
工具不拟合一个有利于得分的变换，不把未知当作自由空间。

输出分别包含已知覆盖率、正确自由空间覆盖率、可达域错误占用率、
真实障碍物被判为 free 的计数，以及剩余 unknown / 未确认 free 连通块。
概率介于 free 与 occupied 阈值之间的格子独立列为 uncertain；这类
格子可以是已知，但没有确认可通行。数据长度、占用值、有限数、尺寸、
footprint 计算工作量及文件大小都先作有界校验。

执行时设置原生生成消息路径，例如：

```bash
PYTHONPATH=/workspace/autonomy/build/autonomy/automsgs/proto/gen/python \
  /opt/venv/bin/python3 \
  /workspace/autonomy/src/autonomy/scripts/compare_exploration_maps.py \
  --ground-truth /absolute/recording/ground_truth_map.pb \
  --algorithm-map /absolute/recording/algorithm_map.pb \
  --start-pose /absolute/recording/start_pose.pb \
  --robot-radius 0.25 \
  --report /absolute/recording/map_comparison.json
```

脚本拒绝真值与算法输入为同一文件或相同字节；仍显式输出
`independent_map_provenance_verified=false` 和 `exploration_accepted=false`。
独立采集来源、任务终态、真实地图融合/保存、时序以及控制执行证据仍需
由实际运行提供，单份地图得分不证明它们已经成立。

`scripts/tests/test_compare_exploration_maps.py` 使用真实生成的 automsgs
类型构造小型合成回归地图，覆盖未知、错误占用、中间概率、不同地图
范围、封闭区域、禁止切角、footprint 与非法输入。它们只验证离线指标
语义，不能作为 autosim 探索或 SLAM 融合的替代证据。

本次在 SpaceHero 内使用实际生成的 automsgs Python 模块执行上述回归，
**11/11 通过**，日志为
`docs/validation/2026-11-18-v2.50-offline-map-comparison-tests.log`，
记录为同名前缀 `.json`。这个结果不改变完整探索尚未启动的验收状态。

## 小结

这一段把 Vista 路线、Session 工厂、DeFM 特征、控制器准入与真实 autosim 启动接成可运行的链路，
并用离线真值工具给出覆盖口径。平台装配的后果见下一段记录。

## 延伸阅读

- 索引与读法：[探索原生构建与验证](11_native_exploration_validation.md)
- 上一段：[v2.38–v2.43 的验证记录](12_native_validation_v238_v250.md)
- 下一段：[v2.51–v2.76 的验证记录](14_native_validation_v251_v276.md)
