# 探索任务的阶段与完成判定

探索任务的执行分成观测、选点、完成判定与丢失恢复四段，每段都有明确的拒绝条件。本页只讲任务内部怎么推进，平台怎么接入见下一段。

## BT 阶段

当前探索节点包括 `SensorReady`、`UpdateExploration`、
`SelectObservationPose`、`AdaptObservationPose`、`ObserveAtPose`、
`CheckExplorationCompletion`、`ReturnToStart` 和 `SaveExplorationMap`。
节点向 Session 请求阶段并轮询匹配的 `PhaseTicket`，不在 tick 中阻塞等待
服务。暂停、取消和重启优先处理，旧阶段不能影响新的任务世代。

原生 FollowPath 把路径内部点、帧和身份纳入参考判断。取消请求被接收、
远端动作终止，以及机器人实际停稳是三种不同状态。
运动派发 gate 用于避免取消/任务替换后继续发送新动作，它不制造物理
停止回执。

## 信息增益与效率

覆盖单元具有稳定 ID、种类、几何、面积/权重、目标质量和必需传感器集合。
预测质量先按目标质量归一化并在完成处饱和，然后计算相对于已实测质量和
本轮已预约观测的正向改善。相同单元和来源取最大值去重，不能把 LiDAR 与
RGB-D 对同一几何的重复观察直接相加。

不要求特定源的单元使用任一真实来源的质量改善；要求两种来源的单元分别
维护两份质量。覆盖增益结合类别尺度及面积/权重，选择再计入路线距离、
转向时间、观察时间及返回路径。相机/点云可视模型提供视场、量程、遮挡
和观测质量约束。DeFM tokens 不单独生成已观测覆盖证明。

效率来自全局区域排序、局部互补覆盖选择、共享路线查询及增量图更新。
公平重访与完整栅格/yaw 遍历避免低即时收益的区域一直被高收益区域挤出。
`maximum_examined` 限制连不可行候选也计算在内的单次枚举工作。

## 跨进程路线查询

任务进程通过 `integration/native_far_path_provider.hpp/.cpp` 复用 PlannerServer
的 `/get_plan`。调用方向是探索 worker → 原生 autolink GetPlan → 服务器已配置的
FarPlanner → 同一张持久化增量图 → automsgs Path 与实际图证据 → worker 结果。
同进程嵌入使用 `FarPathProvider`；两个实现都满足现有 `PathProvider` 接口。

构造时传入已有 task 通信 Node，配置明确的 planner id、frame、响应超时和
路径点上限；再将同一个 provider 传给策略、GoalPoseAdapter 和 ExplorationSession。
跨进程组装不能另外实例化 FarRoutePlanner，也不能在 `update_route_map` 中维护
一份任务私有图。服务器通过自己的地图读取源完成更新。

每次路径查询保持精确起终点与观测朝向，路径随自身证据返回；`Evidence()`
则通过独立只读请求刷新 graph owner 的前缀。单客户端对请求进行串行化，
超时与取消保留未完成 future，迟到结果不参与下一目标。无服务、旧协议和
非法响应产生查询错误，进入原有 worker 的错误/重试路径；它们不能提供区域
不可达证明，也不能满足完成判据。

在原始响应预算内，`retry_interval` 允许同一只读 GetPlan 请求重传。重传复用同一个原生
sequence/promise 与业务 token，解决晚发现接收器时的首包丢失，不扩张客户端 pending 队列；
暂停、取消或超时后停止重传。

销毁顺序决定会不会丢回复：客户端先关回调入口再释放 transport；服务端先关入口、清待执行队列，
等 worker 真正退出后再退拓扑、释放端点，以保证已进入请求的回复通道还在。异步历史发送持独立
快照，不引用已销毁的发送器；历史接收用拥有独立状态的静态任务，到达标志是共享原子变量。
所有接收传输的分发器监听器复制基类回调状态，析构时先关转发并等调用退出。

该适配器及原生 Session 工厂已实现；平台仍需提供实际定位、地图融合和
前缀回执。接口和测试可用不等于整机探索部署已完成。

## 原生 Session 工厂与平台接入

`integration/native_session_factory.hpp/.cpp` 提供
`ConfigureNativeExploration(task, node, configuration, platform)`。它直接使用
远端 TaskServer 现有的 `exploration()` 和 `node()`，不需要修改 TaskServer。
在 TaskServer 已配置、任务空闲时安装；配置完成后可按原有顺序启动服务器。

```cpp
// server 为已完成 Configure 的原生 TaskServer。
// configuration 和 platform 由实际设备/定位器/地图后端提供。
const bool installed = autonomy::task::exploration::ConfigureNativeExploration(
    server.exploration(), server.node(), configuration, platform);
```

`NativeExplorationConfiguration` 汇集 Session、覆盖选择、输入源和路线参数。
三个位置的 `SensorMode` 必须一致；RGB-D 模式只配置实际相机，LiDAR 模式
只配置实际束方向和外参，联合模式配置二者。执行模式必须在
`validated_controller_modes` 中明确列出；工厂不会自动声明模型已经适配。

工厂在调用线程核验话题、范围、模式、内参、外参和工作预算，然后一次性
安装 Session 工厂与源配置。源和工厂共享一个配置修订，活动或暂停任务、
不同 Node、输入/运动故障均拒绝替换。旧 Reader 必须由 owner 实际退役后
才能按新配置创建，配置成功不代表新订阅已就绪。

实际 owner 创建 Session 时，先取得本世代 `NavigationServices` 的协作许可
派发器，再调用平台 `create_mapping_services`。融合必须提供
`request_map_refresh`、`poll_map_refresh` 和 `cancel_mapping`；要求保存时还
必须提供 `save_map`、`poll_map_save`。平台不得覆盖导航回调或
`update_route_map`。随后创建一个 `NativeFarPathProvider`，共享给覆盖策略、
目标位姿适配器和 Session，服务器继续持有唯一的增量图。工厂返回尚未启动的
BT Session；异常由任务 owner 关闭派发器和会话，报告失败。

`NativeExplorationPlatform` 的 `localization` 和 `clock` 必须来自实际定位链。
每个采集时刻的证明需匹配路线坐标系、实际标定修订，以及
`world_from_base * base_from_sensor == world_from_sensor`。RGB-D 的实际
CameraInfo 必须匹配覆盖模型内参；不一致锁存标定错误，不能让预测视域
使用另一套相机参数。`prepare_mapping` 在目标明确要求启用建图时调用。
这些检查只核验供应者契约，不把请求接收、Reader 创建或文件存在视为融合/
保存成功。平台必须通过版本化实际回执确认观测前缀和持久化完成。

## 完成与无法完成

有限分辨率任务的完成要求：没有活跃边界、待观测单元、待重访和未解决区域；完成相容的公平遍历及栅格复核；感知与定位健康；实际地图和图分别
覆盖同一个固定观测前缀；多轮新证据下结论稳定。

质量提高更新 measured revision，不无故重启候选遍历；新增覆盖要求、
几何变化、传感器能力变化和可达性起点变化会使旧遍历证明失效。
遍历证明还有明确寿命。预算不足、尚有无法观察区域、定位故障和取消都
有各自结果，不能统一返回完成。

完整性适用于指定任务边界、分辨率和传感器能力下可达且可观测的覆盖域。
关闭房间、永久遮挡、反光透明物体以及无法确认的区域保留未完成说明。
源码判据和单元测试不能证明整个真实建筑已被全部探索。

## 丢失恢复与保存

完成请求捕获有限观测前缀，后续正常输入不会造成无限尾部追赶。
发生丢失时记录最早/最近丢失序号和恢复世代，阻止错误完成。
重新观测恢复需要新的实际覆盖、全任务范围地图回执及对应图证据。
要求保留原始数据的任务必须核验原始重放，不能用重新拍摄替代。

完成、返回和地图保存分别记录。`request_map_refresh` 被接收不代表融合
结束，`save_map` 返回接收成功不代表数据已经落盘。
实际定位、地图融合/持久化和反馈执行还需与部署平台接通并验证。

## 小结

四段共用同一套身份化输入与覆盖账本。完成判定的依据是真实观测，不是信息增益预测；丢失恢复也不能把主动丢弃当成序号缺口。

## 延伸阅读

- 任务总览：[多传感器室内探索任务](08_multisensor_exploration.md)
- 观测输入：[探索任务的多传感器观测入口](../10_Perception/13_multisensor_observation.md)
- 下一段：[探索任务的原生接入与协作许可](10_exploration_native_integration.md)
