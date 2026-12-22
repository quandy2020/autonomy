# 多传感器室内探索任务

探索位于 `autonomy/task/exploration/`，是任务策略。全局路线由
`autonomy/planning/planner/far_planner/` 提供，局部控制接入 PolicyController。
保留 TARE 的全局区域访问顺序和局部覆盖思路，以
`HierarchicalCoverageStrategy` 表达职责，不创建 `tare/` 目录。

## 所有权与目录职责

`ExplorationTask` 负责原生任务生命周期与身份化输入。七条所有权规则：

| 规则 | 具体表现 |
|---|---|
| 一次装配 | `ConfigureNativeExploration()` 装上 Session 工厂、传感器配置与采集时刻定位查询 |
| 也可分步 | `ConfigureSession()` 与 `ConfigureObservationSource()` 仍可单独接入 |
| Reader 由 owner 管 | 预 START、START 替换与终态都由 task owner 管理 |
| 替换先退役 | 暂停/恢复保留序号；替换必须等旧 Reader 成功退役 |
| 退役失败即锁存 | 超时或失败时锁存输入错误，拒绝新的 START |
| 三个回执分开审计 | 输入清理 future、机器人停止回执与地图落盘回执各自记账 |
| 单一写入者 | `ExplorationSession` 独占状态、观测账本、完成证据与异步阶段 |

最后一条配一个约束：迟到结果要过身份与依赖版本检查才被接纳。

| 目录 | 职责 |
|---|---|
| `strategy/` | 分层覆盖选择与可恢复的候选遍历 |
| `frontier/` | 边界提取、公平重访、暂时不可达记录 |
| `coverage/` | 覆盖账本、增益、局部覆盖路线与完成判据 |
| `viewpoint/` `observation/` | 位置与 yaw 候选、真实传感器可视模型 |
| `region/` `routing/` | 区域管理、历史通行关系、访问顺序优化 |
| `integration/` | 读地图、查 Vista、目标位姿适配、导航派发 |
| `plugins/` | 原生 BT 动作、条件与阶段驱动 |

地图所有权留在已有 map 模块；PlannerServer 持有一份增量 Vista 图。BT 与自动驱动是可选择的
Session 驱动方式，不会同时发运动目标。NavigationTask 的 invocation gate 约束本次任务的动作派发。

## 完整数据流

![探索的十三步与四条不变量](images/fig_exploration_flow.png)

左列是「拿到输入、确认覆盖」的前半段，右列是「选点、派发、复核、存档」的后半段。右栏四条不变量
决定了哪些捷径不被允许，尤其第二条与第三条：迟到结果要过身份与版本检查，到达替代位姿不算完成
观测意图。

配置与任务启动 → 原生 RGB-D/LiDAR 观测入口 → 采集时刻定位及原子数据包
→ 有限输入前缀处理 → 实测覆盖确认 → 原有地图融合回执与读取副本
→ Vista 增量更新 → 全局区域排序/局部覆盖选择 → 观察目标位姿适配
→ 原生导航派发 → 到达与实际视角确认 → 重选或完成复核 → 返回与地图保存。

`SelectObservationPose` 选择观察意图；`AdaptObservationPose` 调整位置和
yaw，同时保留该意图的必需观测。到达某个替代位置不等于观测意图已完成。
目标区域未知时应获取实际观测，不能因为信息缺失就宣称不可达或完成。
二维路线模型不能代替三维局部执行安全。

任务内部推进与平台接入拆成两页：

- 观测、选点、完成与丢失恢复：[探索任务的阶段与完成判定](09_exploration_stages_completion.md)
- 会话工厂、协作许可与部署核查：[探索任务的原生接入与协作许可](10_exploration_native_integration.md)

## 小结

多传感器探索的验收核心是「真实覆盖」，不是「预测收益」。真值 OccupancyGrid 只进离线比较
脚本，按固定的起点连通自由域分别量已知程度、正确 free 覆盖、错误占用与剩余未知；算法自己
报的信息增益、目标到达数、消息条数都不能替代它。

比较前必须先对齐 frame、resolution 与原点，否则数字没有意义。

## 延伸阅读

- 观测输入怎么接：[探索任务的多传感器观测入口](../10_Perception/13_multisensor_observation.md)
- 构建与证据：[探索原生构建与验证](11_native_exploration_validation.md)
- 任务层总览：[任务概览](01_overview.md)

下一段：[探索任务的阶段与完成判定](09_exploration_stages_completion.md)。
