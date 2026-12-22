# 探索原生构建与验证

验证按版本累积：每节写做了什么、数值多少、证明了什么、没证明什么。远端源码位于
`/home/quandy/workspace/github/autonomy/src/autonomy`；SpaceHero 内源码为
`/workspace/autonomy/src/autonomy`，构建目录为 `/workspace/autonomy/build/autonomy`。

![怎么读这份验证流水](images/fig_validation_log.png)

本页按版本累积，共 25 节记录。每节的写法固定：做了什么、数值多少、证明了什么、没证明什么；每条结论
都配一个 `docs/validation/<日期>-<版本>-<主题>/` 证据目录，正文数字都能从里面的文件重算。读的时候
只看结论句与证据目录，不必逐行读日志。

:::{note}
**不是每一条的证据都随仓库提交。** `docs/validation/` 现有 361 个文件，覆盖 v2.8–v2.15、
v2.35–v2.50 与 v2.124；正文里 v2.52–v2.63 那几节引用的证据目录与 JSON 在当前检出里找不到。
遇到这类引用，把数值当历史记录读，并在验证归档里找回文件后再复核。
:::

:::{note}
**两种命名不要混。** CTest 用例名用点号，如 `autonomy.planning.far_incremental_graph`；对应的可执行文件用
下划线，如 `autonomy_far_incremental_graph_test`。本页正文写 `ctest -R` 时用点号名，写直接运行命令时用
下划线名。看到点号名先按用例理解，不要当成 `bin/` 下的进程。
:::

## 版本索引

各节的版本号与主题。点主题跳到那一节；顺序就是时间顺序。

| 版本 | 主题 |
|---|---|
| v2.38 | {ref}`增量图版本连续性与数值边界 <v2-38>` |
| v2.39 | {ref}`共享样条求导缓存 <v2-39>` |
| v2.40 | {ref}`协作导航许可 <v2-40>` |
| v2.41 | {ref}`共享样条起始状态求解 <v2-41>` |
| v2.42 | {ref}`探索父子导航所有权 <v2-42>` |
| v2.43 | {ref}`任务 owner 管理原生观测订阅 <v2-43>` |
| v2.44 | {ref}`共享 Vista 图的原生路线服务 <v2-44>` |
| v2.45 | {ref}`原生 Session 工厂 <v2-45>` |
| v2.47 | {ref}`真实 DeFM 与原生 RAW 特征接口 <v2-47>` |
| v2.48 | {ref}`原生控制器消费准入参考 <v2-48>` |
| v2.49–v2.50 | {ref}`真实 autosim 启动与生产应用验证 <v2-49-2-50>` |
| — | {ref}`离线真值与算法覆盖地图比较工具 <tool-offline-gt>` |
| v2.51–v2.57 | {ref}`定位应用与真实 RGB-D 建图 <v2-51-2-57>` |
| — | {ref}`显式离线投影 <tool-explicit-projection>` |
| v2.61–v2.64 | {ref}`原生延迟定位、精确采集时间和定位缓存 <v2-61-2-64>` |
| v2.65–v2.69 | {ref}`实际 mapper 和 task_main 平台接入 <v2-65-2-69>` |
| v2.70–v2.76 | {ref}`原有控制服务接入与误完成修复 <v2-70-2-76>` |
| v2.77–v2.78 | {ref}`导航域记录与渲染/TF 外参冲突 <v2-77-2-78>` |
| v2.79–v2.80 | {ref}`实测目标账本与 GT 离线对比 <v2-79-2-80>` |
| v2.81 | {ref}`离线 DeFM 条件头训练入口 <v2-81>` |
| v2.84–v2.88 | {ref}`连接恢复、真实 checkpoint 与同图条件输入 <v2-84-2-88>` |
| v2.89–v2.95 | {ref}`真实专家先导训练与 token 去噪图 <v2-89-2-95>` |
| v2.97–v2.103 | {ref}`四帧原生消费与独立推理验证 <v2-97-2-103>` |
| v2.105–v2.106 | {ref}`原有 PolicyPipeline 的共享历史注入 <v2-105-2-106>` |
| v2.124 | {ref}`autosim RGB-D 自主探索验证 <v2-124>` |

## 同步边界

`scripts/sync_native_exploration.py` 接受经过检查的明确文件清单，核对本地
内容摘要与远端预期摘要后逐个备份、原子替换并复验。没有隐式目录覆盖。
`autonomy/map` 的 471 个文件和远端 TaskServer 由独立摘要基线保护。
连接中断后需重新检查远端，不能仅凭客户端超时断言没有写入。

本次保留原生深度 critic 的 `local_esdf`，新增 `execution_esdf`。
Control CMake 从实时远端版本合并，保留原有 SanD 测试和
`BUILD_TESTING` 处理。新增场景程序自带 `main`，直接注册到 CTest，
不套用 GTest XML 验证器。

## 实际容器构建

可以进入用户指定环境执行：

```bash
docker exec -it SpaceHero /bin/bash
cmake -S /workspace/autonomy/src/autonomy \
      -B /workspace/autonomy/build/autonomy \
      -DAUTONOMY_BUILD_EXPLORATION_TESTS=ON
cmake --build /workspace/autonomy/build/autonomy \
      --target autonomy_planning autonomy_task autonomy_control -j 4
```

`scripts/validate_native_exploration.py` 进一步构建相关测试目标，
在真实构建树中运行 CTest，并保存每一步日志及源码摘要。它使用实际
autonomy 库、autolink、automsgs 生成类型和原生 BT，没有编译暂存替身。
启用探索检查选项；DeFM 检查同时显式启用现有 ONNX 后端，不把可选域全部开启。

测试覆盖包括：原生观测 Reader 生命周期、消息布局、观测入口退役与丢失；
Vista 地图/服务器接入；BT runner 和 typed task；NavigationTask 及动作
派发竞争；路径完整身份与结果等待；分层策略、公平遍历、有限观测前缀及
丢失恢复；物理时间样条、差速底盘、实测地面与全身几何准入。

## 证据与状态

2026 年 11 月 18 日，v2.35 的真实原生 configure 和三个库 build 均返回 0，
最终 CTest **26/26 通过，耗时 3.92 秒**。同步前后均核验全部 471 个 map
文件未变化、TaskServer 保留。首轮 build 已通过但 CTest 为 25/26：
`SensorPacketRejectionLoss` 把明确拒绝误当成序号缺口。修正测试后检查
`historical_discards` 保存序号 17，且 `historical_gaps` 不制造缺口。
生产拒绝/丢失处理没有为通过测试而放宽。

v2.36 新增反馈跟踪器、不可变准入证书和跟踪/停止回执场景。
三个库及 27 个测试目标的真实原生 build 返回 0，最终 CTest
**27/27 通过，耗时 3.96 秒**。验证前后核对 201 项源码/配置/证据摘要，
所有 471 个 map 文件和 TaskServer 仍保留。

新增场景验证实际点云/地面准入、proposal 可变别名隔离、指令时限、
健康/身份/重放拒绝、反馈越界、错误或过期安全回执、超时/异常、校验期间
停止和回调重入、停止权威匹配及计划时刻的物理 C2 切换。
指令几何与停止权威为受控依赖；没有把模拟回执解释为实际硬件证明。

- `docs/validation/2026-11-18-v2.35-native-sync-manifest.json`：82 项源码/config 同步。
- `docs/validation/2026-11-18-v2.35-control-test-sync-manifest.json`：测试注册修正。
- `docs/validation/2026-11-18-v2.35-native-validation.json`：实际原生 configure/build/CTest。
- `docs/validation/2026-11-18-v2.35-native-final-sync-manifest.json`：20 项注释、文档及测试修正同步。
- `docs/validation/2026-11-18-v2.35-native-final-validation.json`：最终 26/26 的实际原生结果。
- 同名 `-configure.log`、`-build.log`、`-tests.log`：每一步原始输出。
- `docs/validation/2026-11-18-v2.36-native-sync-manifest.json`：跟踪器、文档和既有证据共 16 项同步。
- `docs/validation/2026-11-18-v2.36-native-validation.json`：最终 27/27 的实际原生结果。
- `docs/validation/2026-11-18-v2.36-native-validation-tests.log`：27 项原始 CTest 输出。
- `docs/validation/2026-11-18-v2.36-local-validation.json`：同一跟踪器源码的独立 Opt build/CTest 记录。

这些检查仍不包括独立 SLAM、真实地图融合/落盘、DeFM 推理权重、三模式
SanD 模型训练、独立指令扫掠与实际停止权威，
以及 Orin 和机器人任务验收。
每个未完成接入应保持单独记录，不能由 CTest 全通过推断整体系统可部署。

v2.37 的控制改动使用 `common/math` 的样条实现、现有 NMPC/MPPI 和
`automsgs::Path/PoseStamped/TwistStamped`。新增原生适配检查目标为
`control.policy_native_spline_tracker_test`。它包含实际两个控制器在既有
costmap 上的有界求解，以及参考/反馈/生命周期场景；模型生成和硬件
闭环仍不在该检查范围内。

2026 年 11 月 18 日，v2.37 最终实际原生 configure、三个库及测试目标
build 均返回 0，CTest **28/28 通过，耗时 4.11 秒**。验证前后核对
222 项源码/配置/既有证据摘要，471 个 map 文件未变，TaskServer 保留。
同时保留用户在 `autonomy/task/CMakeLists.txt` 中新增的充电测试注册。

首轮 CTest 为 27/28：MPPI 的自由空间夹具采用圆形机器人，默认
CostCritic 却请求了不存在的完整 footprint。修正夹具，使 CostCritic
保持启用并按圆形机器人校验，使用既有 API 显式填充自由空间；同时
调整断言顺序，保留求解后生成的诊断。未修改 map 或原生求解器来通过测试。
最终回归还覆盖原生返回成功但未写入 Twist 的拒绝，以及失败后的参考
失效。安全层否决后也清除上一规划先验和复用标志。

Opt 的共享样条回归记录为 **22/22 通过，耗时 10.32 秒**，包括
非均匀结点、导数控制点界、物理时间求导及 C2 接续；该记录不包含
原生 NMPC/MPPI 求解，二者由上述真实容器检查覆盖。

- `docs/validation/2026-11-18-v2.37-native-spline-final-validation.json`：保留首轮失败及日志摘要。
- `docs/validation/2026-11-18-v2.37-native-spline-verified-manifest.json`：最终原生修复清单与保护基线。
- `docs/validation/2026-11-18-v2.37-native-spline-verified-sync.json`：明确文件同步与备份记录。
- `docs/validation/2026-11-18-v2.37-native-spline-verified-validation.json`：最终实际原生 configure/build/CTest。
- 同名 `-configure.log`、`-build.log`、`-tests.log`：最终三阶段原始输出。
- `docs/validation/2026-11-18-v2.37-local-common-math-validation.json`：Opt 共享样条回归与源码摘要。

`Path` 只保留几何参考，不能以这组结果推断最终 Twist 的 jerk、
障碍场景的闭环安全、训练模型性能或实际硬件停稳已经验收。

验证流水按时间拆成三段，版本索引的锚点不变：

- v2.38–v2.50：[增量图、协作许可与真实 autosim](12_native_validation_v238_v250.md)
- v2.51–v2.76：[定位、建图与平台接入](14_native_validation_v251_v276.md)
- v2.77–v2.124：[外参、账本、训练与自主探索](15_native_validation_v277_v2124.md)

## 小结

这一页是按版本累积的验证流水，读法只有一条：先看每条的结论句，再看它的证据目录。各条共同
的结构是「做了什么、数值多少、这轮证明了什么、没证明什么」。

最新一轮（v2.124）的关键数字：净位移 `2.105 m`、算法已知占据格 `453` 增至 `1799`、覆盖账本
`131` 增至 `1223` 格（其中 `1162` 格质量确认，确认率 `96.66%`）、0.05 m GT 栅格上已知覆盖率
`43.35%`、错误占用率 `0.33%`。这些证明移动、建图、覆盖账本与安全执行链路都已工作。

没证明的是完整房间探索：任务状态为未完成，按预算终止后保存地图，
`complete_scene_exploration_verified` 仍为 `false`。`passed=true` 只表示本轮阈值全过。

## 延伸阅读

- 平台的输入与装配：[RGB-D 探索平台的原生装配](17_native_rgbd_platform.md)
- 覆盖怎么量：[多传感器室内探索任务](08_multisensor_exploration.md)
- 执行安全侧：[SanD 的物理时间轨迹与执行安全](../09_Control/controller/08_sand_execution_safety.md)

下一段：[v2.38–v2.50 的验证记录](12_native_validation_v238_v250.md)。
