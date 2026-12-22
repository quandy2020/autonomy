# 探索验证：v2.97–v2.124

v2.97 到 v2.124 的记录集中在四帧原生消费、共享历史注入与真实自主探索，末尾给出覆盖数字。

## v2.97–v2.103：四帧原生消费与独立推理验证

原有 MakeDefmTensorFrame 为单帧 `[1,N,D]`，新去噪头需要四帧
`[1,4,N,D]`。新增 MakeDefmHistoryTensorFrame 使用原始不可变特征
组帧，逐帧复用严格的标定/时间/有限值检查。缺失、重复、乱序、
相机尺寸/标定或轴不一致不能成为合法输入。组帧不执行 DeFM，不
额外归一化，也不以最新帧续期旧上下文。新增真实 DeFM 回归验证
该输入能经过已有 RAW encoder，并保留旧帧失效时的拒绝。

v2.97 构建完成、特征/历史用例通过，但路由服务用例失败。实际
进程检查发现另有 autonomy.planning、autonomy.control 和
autonomy.task 正在运行，固定 `/get_plan` 等端点可能选到另一
实例。失败记录保留，不被称为全套通过；未停止其他用户实例。
传输层也在并行修改，相关源码摘要检查中止记录被保留。

为独立验证模型消费，导出程序生成来自实际 held-out run 的四组
Image 历史及 Torch 输出，各文件与头部/DeFM 图都有摘要记录。
像素是真实专家数据，Header 时间及相机元数据为明确标记的离线
测试参数，不构造定位、覆盖或运动凭据。

v2.101 在 SpaceHero 独立临时目录编译 C++ 测试，采用现有实际
DeFM 测试目标的编译/链接参数，链接当前真实生产库；没有伪造
头文件、库或随机模型，也不重建运行中的库。实际深度经过原生
DeFM、四帧 TensorFrame、RAW 和 Engine 后进入训练过的 token
去噪图。四组与 Torch 输出的最大绝对误差约 `8.34465e-7`，
原生测试通过。输入、模型、链接库及编译参数前后摘要一致。
报告为 `2026-11-19-v2.101-native-linked-head-validation.json`
及同名前缀日志。它只证明实际 C++ 张量推理和输入完整性，
在线 PolicyPipeline、NMPC/MPPI 执行及安全运动仍未验证。

v2.102 的完整原生验证器先检查固定服务端点是否由实际应用占用。
当前存在这些服务，检查在 configure/build/test 前明确拒绝启动，
没有把跳过的用例报为通过。新的单独推理不使用这些在线端点。

专家下载诊断也发现了真实失败：旧 16 MB 区块批次存在 170 个
残片，超过 12 个工作线程，而没有任何成功 `.range` 文件。
按原记录代码的成功路径，至少 158 个任务已失败，主进程仍在
清理排队工作，不能由存活 PID 和 downloading 字段判为有效等待。
已核对 PID/启动时间并停止本次进程，确认退出后保留原始残片。

v2.103 以 1 MB 区块及 8 个并发请求继续实际 HTTPS 下载，使用
有界队列、有限重试/请求时间并及时记录失败。可复用旧失败请求
中收到的完整小块，但所有小块仍须在最终完整 archive SHA256
一致后才可用于正式训练。实际日志已从复用的 241 块增长到
257 块，传输在继续；不再用失败排队或先导专家代替完整数据。

完整目标仍未通过：上一规划因果条件、完整训练、在线原生头部
消费、起始安全观测、实际移动探索、整域覆盖/GT 对比、返回与
保存仍需实际验证。此阶段没有产生任何新的运动许可。

(v2-105-2-106)=
## v2.105–v2.106：原有 PolicyPipeline 的共享历史注入

原有 Pipeline 的 SetDepthFeatures 只面向单帧。新增
SetDepthFeatureHistory 按实际激活模型声明组装 `[1,T,N,D]`；
完整输入要求、原始时间/标定、最早过期时间由已经验证的历史适配
函数保留。ZERO_FILL 模式不能接受这一路，失败更新会使该 RAW
槽失效，避免残留旧成功历史继续参与推理。没有改变 common/math
样条和底盘消息结构。

新增检查使用实际 held-out 专家和训练过的 ONNX，既检查原生
Engine，也由 PolicyPipeline 加载真实模型并通过原有 PolicyModel
推理。四组预测与 Torch 参照一致；缺失新输入清除旧可用历史，
有效完整输入可恢复，过期上下文仍拒绝。SpaceHero 独立目录的
CMake 构建和原生检查通过，真实链接库与模型/源码前后摘要一致。
记录为 `2026-11-19-v2.106-native-policy-head-validation.json`。

这是输入接口及实际模型推理验证，不是 ComputeCommand 的整条
控制周期或真实运动；不会用先导模型向机器人发非零命令。实际
感知回调、扩散采样与安全选择、原有 NMPC/MPPI 和停止 authority
仍需完整接入。全套固定服务测试需要与其他正在运行的实例隔离。
全量专家下载继续由本次已确认的有限小块传输进程处理，部分块和
模型试验不替代完整训练、安全起始观测或探索终态验证。

(v2-124)=
## v2.124：autosim RGB-D 自主探索验证

本轮在 `SpaceHeroValidation` 中重新构建 `autonomy_control`、
`autonomy_planning`、`autonomy_task` 与 `autonomy.task`，构建返回 0。
相关 7 项原生回归全部通过；完整 CTest 为 43/43，通过项包括
`autonomy.control.native_controller_io`、`autonomy.exploration.exploration_phase`、
`autonomy.exploration.native_session_factory` 和 `autonomy.native.far_planner`。
DeFM encoder 专项使用宿主机已有的冻结模型及 `parity.json`，复制到隔离
容器后校验摘要为 `334320ee...99c4` 和 `b8b5d4ea...50bf`，测试通过。

autosim 使用 Habitat `17DRP5sb8fy`、Atlas RGB-D SLAM、实际
`autonomy.task`、Vista、SanD 和 MPPI。启动观测先完成一次累计 2π 的
原地旋转，回到原航向；每个观测目标先按行进方向到达位置，再通过既有
`/spin` action 原地旋转到相机要求的观察航向。验证记录包含 1800 帧 RGB、
1800 帧深度、1799 组健康定位关联、458 条非零实际命令，定位异常为 0。

机器人使用 140 s 探索预算，按部分预算结束并完成地图保存。GT 记录了
`2.105 m` 的净位移；算法已知占据格从 `453` 增至 `1799`。覆盖账本从
`131` 个要求格增至 `1223` 个，其中 `1162` 个质量确认，投影后确认率为
`96.66%`。离线把 0.15 m 原生地图通过首帧 GT/原生位姿对推导的变换投影
到 0.05 m GT 栅格，起点可连通自由域内已知覆盖率 `43.35%`，错误占用率
`0.33%`。这些数值说明实际移动、建图、覆盖账本和安全执行链路已经工作，
但本轮不是完整房间探索：最后任务状态为未完成，按预算终止后保存地图。

证据目录为
`docs/validation/2026-11-20-v2.124-native-exploration/`，包含原始
`report.json`、`task.log`、起止位姿、原生占据/覆盖、GT 地图、显式
变换、投影地图、`map-comparison.json` 和带阈值的
`validation-summary.json` 和 `ctest-43.log`。`validation-summary.json` 的 `passed=true`
只表示本轮可行性阈值全部满足；`complete_scene_exploration_verified`
仍为 `false`。

## 小结

最后三节把四帧消费、共享历史与自主探索接到一起：净位移、占据格与覆盖账本都有实测值。`complete_scene_exploration_verified` 仍为 `false`，完整房间探索没有证明。

## 延伸阅读

- 索引与读法：[探索原生构建与验证](11_native_exploration_validation.md)
- 平台装配：[RGB-D 探索平台的原生装配](17_native_rgbd_platform.md)
- 下一章：[开发工具指南](../18_Tools/00_guide.md)
