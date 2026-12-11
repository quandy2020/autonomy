# 探索任务的多传感器观测入口

观测入口位于 `autonomy/common/observation/`，读取 autolink 的原生
Image、CameraInfo 和 PointCloud2 消息，构造具有采集时刻、标定、位姿及
来源信息的 `ObservationPacket`。它不拥有定位器、地图或运动控制器。

## 三种传感器配置

![三种配置、一条管线、七个环节](images/fig_observation_ingress.png)

左侧三种配置只决定哪些源进得来；右侧七个环节对三者完全相同，尤其第 4 步与第 6 步：定位证明
必须对应采集时刻，身份必须在解码前捕获。左下的四样东西都不能替代定位健康证明。

- 只用激光：真实三维点云、该点云源的采集时刻定位证明，以及实际 LiDAR
  可视模型。没有 RGB-D 帧，不向模型填充虚拟图像。
- 只用 RGB-D：真实深度帧、匹配的 CameraInfo、光学帧标定和采集时刻视觉定位证明。
  点云来自实际深度反投影，视场、深度范围和遮挡受相机模型约束。
- 两路并用：两种观测分别保留来源、序号和质量，经过相同地图坐标世代的
  独立定位证明后交给消费者。输入顺序不能改变障碍物优先于自由空间的规则。

这三种叫法是本页对输入组合的称呼，不是配置里的枚举值：代码按「哪些源有数据」判断，
不存在一个名为 `lidar_only` 的开关。

每种配置都需要能够独立工作的定位链路。代码不默认设备具有 IMU。
静态 TF、相同 frame 字符串或预填的初始位姿都不能代替定位健康证明。
运行时输入可用性与任务启动时的覆盖要求分别维护，传感器掉线不能悄悄
降低双源任务的验收要求。

## 输入输出

| 方向 | 内容 | 来源或去向 |
|---|---|---|
| 输入 | `Image`、`CameraInfo`、`PointCloud2` 的原生字节 | autolink Reader，每个源各自一条队列 |
| 输入 | 采集时刻的定位证明 `AcquisitionLocalization` | 定位所有者，按消息时间查询，不由入口插值 |
| 输出 | `ObservationPacket::observation` | 世界系射线，带来源与时间标识，交给 `ExplorationTask` |
| 输出 | `ObservationPacket::depth_view` | 可选的真实深度帧，留给 DeFM 编码 |
| 输出 | `ObservationPacket::acquisition_poses` | 激光逐束位姿证明；RGB-D 为空 |
| 拒绝 | `ObservationIngressResult` | 八个枚举值区分关闭、模式不符、消息非法、定位或证据非法、下游拒绝与依赖失败 |

输出是一个原子包：定位、射线、深度视图与逐束证明要么同时成立，要么整包不进。

## 数学原理

RGB-D 的每条实测射线由针孔反投影得到。深度 $z$ 是沿光轴的轴向深度，像素 $(u,v)$ 对应

$$
p=\left(\frac{(u-c_x)z}{f_x},\ \frac{(v-c_y)z}{f_y},\ z\right),\qquad
r=\lVert p\rVert,\qquad d=\frac{R\,p}{r}
$$

$r$ 是量测距离，$d$ 是转到世界系后的单位方向，$R$ 来自采集时刻的位姿证明。射线起点取该位姿的平移，
因此同一条射线同时带着「哪一帧、哪个位姿、哪个标定」三个身份。

采样步长 $s$ 只改变枚举的射线数，不改变有效性口径：

$$
N_{\text{rays}}\le\left\lceil\frac{W}{s}\right\rceil
\left\lceil\frac{H}{s}\right\rceil,\qquad
\text{valid\_fraction}=\frac{\#\{\text{有效像素}\}}{W H}
$$

分母始终是整幅图，所以把 $s$ 从 1 调到 4，射线数降到约 $1/16$，而 `valid_fraction` 不变。激光侧同理，
分母是总束数：$\text{valid\_fraction}=\#\{\text{可用束}\}/N_{\text{beams}}$。

观测证据有寿命：$t_{\text{expire}}=t_{\text{capture}}+$ `valid_for`，超过即不可用。默认 0.5 秒，意味着
队列里积压超过半秒的帧会被判过期，而不是被当成新帧。

## 数据流与身份

原生 Reader → 消息布局转换 → 单位/时间/标定校验 → 采集时刻定位查询
→ 原子观测包 → ExplorationTask 的身份化入口 → Session 的有限输入前缀
→ 实测覆盖评估及地图融合请求。

`sensor_message_decoder` 负责真实字节布局、步长、大小端、字段类型、有效
深度及点云读取预算。LiDAR 必须明确给出逐束时间策略；只有显式声明的
瞬时点云才按瞬时采集处理，不能默默把扫描中的运动忽略。

`ObservationIngress` 保持每条射线与采集时刻位姿证明的对应关系。
RGB-D 保留最近真实深度视图，历史缓存不意味着重建或刷新旧帧的采集时间。
`SensorDecodingOptions::rgbd_pixel_stride` 显式限制几何射线枚举。
默认 1 保留原有逐像素语义；原生 RGB-D 平台的 `ray_pixel_stride` 配置
用于控制建图工作量。完整深度视图和有效掩码始终保留，valid_fraction
仍按整个实际图像计算。只有选中且有效的像素产生实测射线；其余像素
没有变成无障碍射线。这一工作预算不替代完整深度的控制安全校验。
身份在解码前捕获，任务被替换后迟到的包不能进入新的任务世代。

## 参数

解码策略在 `SensorDecodingOptions`，延迟关联在 `NativeObservationOptions`，两组默认值都在头文件里。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `rgbd_pixel_stride` | unsigned，1；合法范围 1–32 | 枚举射线的像素步长 | 写 0 或大于 32 直接拒绝该帧 |
| `uint16_depth_scale` | double，0.001 | 16UC1 每单位多少米 | 填错时距离整体缩放，`32FC1` 不受影响 |
| `minimum_range` / `maximum_range` | double，0.1 / 30 m | 激光可用量程 | 放宽会把噪声当障碍，收窄会漏掉近处地面 |
| `maximum_scan_duration` | double，0.5 s | 允许的逐点相对时间上限 | 超过即拒绝，防止把长扫描当瞬时 |
| `instantaneous_cloud` | bool，false | 显式声明整帧同时采集 | 误开会在运动中引入拖影 |
| `expected_scan_points` | size_t，0 | 已知束数，用于完整性校验 | 0 表示不校验完整性 |
| `valid_for` | double，0.5 s | 证据寿命 | 过大时旧位姿被采纳 |
| `maximum_image_pixels` | size_t，1920×1080 | 深度输入的工作上限 | 超限即拒绝，防止大图拖垮实时 |
| `maximum_cloud_points` | size_t，200000 | 点云点数上限 | 同上 |
| `maximum_payload_bytes` | size_t，64 MiB | 单条消息字节上限 | 同上 |
| `localization_wait_timeout` | milliseconds，0 | 等待同帧定位证明的时间 | 0 表示只接同步入口 |
| `localization_queue_size` | uint32，8 | 每源排队与在飞消息数 | 过小在慢定位下丢帧 |
| `localization_queue_bytes` | size_t，32 MiB | 每源保留的序列化字节 | 正在处理的队首也计入 |

原生 RGB-D 平台另有 `ray_pixel_stride`，缺省 4，直接决定建图工作量；它与解码层的
`rgbd_pixel_stride` 是两个开关，前者管平台任务，后者管单帧解码。

## 定位处理延迟与有界关联

视觉定位器可能在深度 Reader 回调之后才完成同一帧的跟踪。原生源支持
显式设置 `localization_wait_timeout`，等待定位所有者提供**原始采集时间**
对应的健康证明。默认值为零，保留同步入口；平台需要延迟关联时应明确
配置等待时间，不能由输入源猜测时间域或定位健康。

启用后，Reader 只保留实际 automsgs 消息和收到深度时锁定的标定，并在
独立工作线程中重试。RGB-D 和 LiDAR 各有一个 FIFO，避免某一传感器等待
定位阻塞另一传感器。`localization_queue_size` 限制每个源的消息数量，
`localization_queue_bytes` 限制保留消息的序列化字节数；正在处理的队首
也计入这两个预算。默认分别为 8 条和 32 MiB。

`localization_retry_interval` 默认 5 ms；等待期限由 steady clock 计量，
测量有效期仍由原有传感器/定位时间域校验。等待不会更新帧时间、延长
有效期、制造缺失位姿或进行未获定位所有者确认的插值。lookup 应是有界、
不阻塞的查询；等待期限约束关联等待，不提供操作系统硬实时保证。
平台的 lookup 和 sink 必须允许工作线程调用。LiDAR 仍检查逐束原始时间，
不会因为末束位姿可用就省略其他射线的证明。

超时按原始接收序号报告丢失。队列满时拒绝新到消息，保留先前队首；
延迟结果记录自己的序号，不能读取处理结束时的最新接收计数。源快照
分别提供待关联数量、超时、溢出和关闭时释放数量，均不是地图融合凭据。
关闭先撤销输入并唤醒工作线程；ReaderRetirement 在独立清理线程中关闭
Reader、join 关联线程并释放保留消息。关联回调中的 `WaitForShutdown`
拒绝等待自己的线程，避免销毁源时自锁。

## Atlas 定位证明的原生缓存

`NativeAtlasLocalization` 接受现有 automsgs `DiagnosticArray` 和
`Odometry`，按原始 Header 的整数秒/纳秒关联。它提供
`ObservationIngress` 所需的采集时刻相机/底盘健康证明，不创建 SLAM、不
订阅 GT、不发布运动，也不拥有探索任务。平台可以从两个实际 Reader 回调
调用 `PushStatus` 和 `PushOdometry`，消息到达顺序不限。

只有同时间、同后端帧、同相机帧的健康状态和有效估计位姿形成有效记录。
诊断版本、实际 `rgbd` 模式、odometry endpoint、进程实例和原始地图身份
都要一致。原始 map id 和 coordinate epoch 可以为零；缓存维护自己的
非零、单调消费者 map epoch。进程重启或后端坐标变化撤销旧世界对齐，
迟到的旧身份状态不能恢复旧证明。

平台必须提供真实 `base_from_camera` 安装变换和非零标定版本，还必须通过
`SetWorldAlignment` 提供 navigation-from-backend 变换。对齐的 Header
必须锚定最新实际健康估计位姿；类本身没有默认世界位姿，也不从 GT 拟合
变换。`LatestBackendPose` 供平台执行真实初始化/安装链组合，
`WorldAlignment` 和 `map_epoch` 供地图读取者使用相同坐标身份。

`Lookup` 只返回指定采集时刻的证明，保持 RGB-D 定位支持掩码。它不会为
LiDAR 声称定位支持，不插值、不匹配最近时间、不以最新位姿替换旧测量。
有效期是采集时间加固定寿命；旧健康状态不会因后续查询续期。默认缓存
128 个完整或待关联记录，原生消息还受元数据大小限制。相同整数时间戳
包含矛盾状态/位姿时该记录失效；两个整数时间戳在 double 时钟中重合时，
该 double 查询被拒绝，不能猜测它对应哪一帧。

该缓存为真实平台装配提供定位 lookup。安装 Reader、相机标定验证、
世界初始化、实际建图融合和任务工厂仍由平台负责，缓存本身不证明探索
已经启动或覆盖已经完成。

## 丢失、降级与关闭

接收序号、最后处理序号、有效实测序号和地图融合序号是不同证据。
队列过载、过期、时间倒退以及位姿/质量拒绝都会留下丢失记录。
原生 Header 没有上游采集序号，因此本地回调序号只能审计接收入口，不能
证明传感器到 Reader 之间没有丢帧。

健康监视器独立检查年龄、有效比例、扫描完整度、定位支持与恢复持续时间。
掉线保持时间只稳定状态，不延长过期数据的有效期。
控制模式必须与已验证的输入源集合精确匹配。

`NativeObservationSource::Shutdown()` 先撤销输入许可，再请求释放 Reader。
`ReaderRetirement` 在回调线程外完成实际关闭与注销。
`WaitForShutdown()` 和关闭 future 用于区分已请求关闭与资源确实退役；
它们不证明机器人已经停稳。

## DeFM 的接入边界

DeFM 应消费经过官方度量预处理的真实深度图，冻结权重，并向决策/控制
提供共享 tokens。DeFM 特征不替代实测几何、定位证明或自由空间证据。
LiDAR 单源配置需要独立的 LiDAR 输入路径和训练/验证，不能伪造 RGB-D
历史来满足深度模型接口。

原生 `DefmEncoder` 已提供真实权重、官方预处理和现有推理后端的共享特征
入口，策略侧通过现有 RAW TensorFrame 进行严格形状和采集期限校验。
实现、导出契约和验收边界见 [冻结深度特征](14_defm_depth_features.md)。
目标设备耗时、DeFM-to-SanD 训练适配和三个控制模式的模型验收仍需分别
完成；观测入口测试通过不能作为这些模型已经部署的证据。

任务侧的丢失恢复见 [多传感器探索任务](../17_Tasks/08_multisensor_exploration.md)，
验证命令见 [原生检查](../17_Tasks/09_native_exploration_validation.md)。

## 任务世代与实际订阅的连接

`ExplorationTask::ConfigureObservationSource()` 接收 TaskServer 实际持有的
shared task、明确的源配置和真实定位器的采集时刻查询。配置必须与 Session
的 `SensorMode` 完全一致，并在任务空闲时安装；输入回调只持有 weak task。
应用可通过 `ConfigureNativeExploration()` 一次安装原生 Session 工厂和源，
详见 [任务组装](../17_Tasks/08_multisensor_exploration.md)。平台仍须提供真实
地图输入与定位器，调用接口不等于这些后端已经配置完成。

原生工厂将实际覆盖相机写入 `expected_depth_camera`，内参及深度有效范围
在安装前检查；接收到的 CameraInfo 必须匹配相同的 width/height/fx/fy/cx/cy。
不一致会清空标定并锁存错误。`depth_calibration_ready` 仅在实际匹配
CameraInfo 被处理后为真，Reader 创建成功不能提前标记相机可用。
采集时刻定位还必须与覆盖外参、坐标系及标定修订一致。独立接入旧接口时
该预期相机参数可不设置，此时仍按原有修订规则锁存实际首份标定。

生产调用位于 `ExplorationTask::Impl::Run()`：任务 owner 每轮先处理生命周期
命令，再协调实际 `NativeObservationSource`。首次 START 前建立世代零输入，
只允许定位就绪种子。START 接受后，旧回调立即失去新世代准入权；owner
请求旧 Reader 退役，等真实关闭 future 成功，再建立最新 START 世代的订阅。
连续 START 只为最新世代重建，不逐个重放已经被替换的请求。

暂停/恢复保留相同 Reader 和接收序号，由 Session 排除暂停期间的覆盖证据。
取消、完成或失败后停止输入，后续 START 建立独立的新世代订阅。配置、Node
或共享时钟更新也需要旧 Reader 成功退役，不能在相同 channel 上覆盖注册。

退役等待使用 `steady_clock`，独立于任务暂停与传感器时间。owner 轮询完成
future，不阻塞等待原生回调退出。超时、关闭失败、Reader 创建失败和未经
新标定版本确认的内参变化会锁存输入错误，阻止自动重建和新 START。
超时后实际退役若最终成功，仍保留此前错误，需外部诊断后重建输入/任务。
`GetObservationSourceSnapshot()` 提供原因与真实 Reader 状态；task Shutdown
并 join owner 后，`ObservationSourceShutdownCompletion()` 用于核验最终
输入清理。它们均不证明机器人停稳、地图融合完成或 SLAM 健康。

原生消息转换、Source 和 `ReaderRetirement` 统一由
`autonomy_navigation_support` 编译一次，Task 与可选 Perception 域共享该实现。
原生输入测试链接同一个生产目标，不再在测试里单独重编这些实现。

## 使用指南

选配置只看两件事：有没有 RGB-D 帧，以及定位能否给出采集时刻的证明。

```text
# 只用激光
channels: [/scan]             # 需要该源的定位证明 + LiDAR 可视模型

# 只用 RGB-D
ray_pixel_stride: 4           # 建图工作量；深度视图与有效掩码仍完整保留
localization_wait_timeout: 300ms   # 视觉定位晚于深度回调时

# 两路并用
# 两条链路各自独立取证明，不共享 frame 字符串或静态 TF
```

按三步验证接入是否正确：

1. 看 `valid_fraction`：与整幅图的有效像素比一致，不随步长变化。
2. 看包内 `stamp` 与定位证明的时间戳：两者必须同源同帧，不能是「最新位姿」。
3. 拔掉一路源：任务覆盖要求不应自动降低，缺源应表现为未满足而不是静默降级。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 帧被直接丢弃 | `rgbd_pixel_stride` 为 0 或大于 32 | 改回 1–32 |
| 距离整体偏大或偏小 | `uint16_depth_scale` 与编码单位不符 | 按传感器手册设 0.001 或实际比例 |
| 点云拖影 | 长扫描被当成瞬时帧 | 关掉 `instantaneous_cloud` 并给逐点时间 |
| 观测被判过期 | 队列积压超过 `valid_for` | 缩短定位等待或提高处理速度 |
| 双源任务静默变单源 | 掉线后覆盖要求被放宽 | 覆盖要求独立维护，缺源即不满足 |
| 迟到帧进了新任务 | 身份在解码后才捕获 | 身份必须解码前锁定 |

## 小结

这套观测入口只有一个目的：让任务在「多源是否就绪、超时后谁负责善后」上不再各写一套。
`GetObservationSourceSnapshot()` 给出原因与真实 Reader 状态，超时退役最终成功也保留此前错误；
`ObservationSourceShutdownCompletion()` 在 join owner 之后核验输入是否清干净。

两者都只回答输入问题，不证明机器人停稳、地图融合完成或 SLAM 健康——那三件事各有自己的
验收口径。

## 延伸阅读

- 任务侧怎么用这些输入：[多传感器室内探索任务](../17_Tasks/08_multisensor_exploration.md)
- 下游看到的只读视图与损失账本：[观测契约与损失记账](../05_Framework/11_observation_contract.md)
- 端到端验证：[探索原生构建与验证](../17_Tasks/09_native_exploration_validation.md)
- 感知域的其他入口：[感知概览](01_overview.md)
