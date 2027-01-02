# 移动机器人交互行为决策规划器（EPSILON + MARC）

本目录记录 [`autonomy/planning/behavior/`](../../behavior/) 的设计动机、算法流程、论文对齐、模块架构、数据流与工程接入方式。该模块无 ROS 依赖，配置参数由纯 `proto3` 的 [`behavior.proto`](../../proto/behavior.proto) 定义，运行时状态与决策树采用原生 C++ `struct`（[`types.hpp`](../../behavior/types.hpp)），几何与动态主体直接复用 `automsgs`，线程池与二维几何算法直接复用 [`autonomy/common/`](../../../common/)。

## 设计动机与问题背景

传统移动机器人导航栈采用“**静态全局路径规划（NavFn / Theta* / FAR）+ 反应式局部控制器（DWA / TEB / MPPI）**”两层架构。在商场、医院、办公楼、园区等高密度人机混行场景中，该架构面临四类典型瓶颈：

1. **机器人冻结问题（Freezing Robot Problem）与震荡**：反应式局部控制器仅做单步或短视避障，将行人视为纯静态/匀速障碍，遇到相向或横穿行人时容易在原地反复急停或左右摇摆。
2. **多模态意图不确定性**：行人在路口、走廊或拐角处可能直行、停让或转向；仅按最可能轨迹（最大似然）规划在低概率高风险意图发生时会发生碰撞，而按所有意图并集规划又过于保守导致无法通行。
3. **非预期性与应急安全缺失**：未来意图在当前时刻尚未揭晓，规划器不能假设“现在就知道行人 1 秒后往哪走”；同时必须保证提交首步控制后，即便最坏情况出现仍存在可安全刹停的回退轨迹。
4. **自动驾驶算法无法直接照搬**：原版 EPSILON 与 MARC 均依赖结构化道路 Frenet 车道坐标、车辆阿克曼动力学及 ROS 生态，无法直接用于无车道线、差速底盘、低速高机动的移动机器人。

**本模块的融合思路**：
- 取 **EPSILON（arXiv:2108.07993）** 之长：用单次切换语义策略树（DCP-Tree）高效生成交互语义种子，用各向异性时空语义走廊（SSC）与 C² 五次 Bézier 曲线保障连续几何安全与平滑性；
- 取 **MARC（arXiv:2308.12021）** 之长：用跨周期贝叶斯信念滤波 + 冲突优先引导分支控制场景规模，用精确 $\text{CVaR}_\alpha$ 尾部风险 + 非预期性树型 iLQR 在共享主干与多分支应急轨迹间取得效率与安全的最优平衡；
- 面向移动机器人彻底重构：去车道 Frenet、去 ROS，引入差速角加速度与轮距耦合、精确两阶段扫掠圆盘栅格、时延前向补偿及 `ControllerServer` 双通道闭环。

## 核心能力

- **EPSILON（arXiv:2108.07993）移动机器人化**：单次切换语义策略树（DCP-Tree）、前缀复用展开、两两及多智能体相互礼让仿真、四向各向异性时空语义走廊（SSC）与 C² 五次 Bézier 最小加加速度平滑。
- **MARC（arXiv:2308.12021）风险感知应急规划**：跨周期贝叶斯意图滤波、冲突优先引导分支（未展开模式保留可达占用并集）、精确离散 $\text{CVaR}_\alpha$ 尾部风险 LP、自适应 Levenberg-Marquardt 阻尼 + 固定制动段传播 + 静态斥力梯度的树型 iLQR。
- **差速底盘安全与闭环**：强制首步后可达的全停回退 `fallback`、角加速度与差速轮距耦合 $|v| + \frac{W}{2}|\omega| \le v_{\max}$、感知-控制时延前向补偿、以及 `ControllerServer` 的 `SpeedLimit` + `BehaviorPath` 双通道接入。

## 文档导航

| 文档 | 内容 |
| --- | --- |
| [EPSILON 与 MARC 论文对齐](alignment.md) | 两篇原论文核心机制与移动机器人领域逐项映射、取舍与源码对照 |
| [模块架构与目录设计](guide/architecture.md) | 顶层入口、`model/` `belief/` `policy/` `optimizer/` 分层职责、`autonomy/common` 复用边界 |
| [算法设计与数学推导](guide/algorithm.md) | DCP-Tree、信念更新、引导分支、CVaR LP、树型 Riccati / iLQR、各向异性 SSC 与五次 Bézier QP |
| [单周期数据流与时序](guide/dataflow.md) | `PomdpPlanner::Plan` 与 `Navigation` 完整数据流、并行根评估与非预期性拓扑 |
| [使用方式、参数表与验证](guide/usage.md) | 独立调用、`ControllerServer` 接线、`Options` 全字段参数表、构建与回归测试 |
| [与 `autonomy/planning` 系统集成](guide/integration.md) | 在规划架构中的定位、统一 `PlannerOptions` 配置、全局重规划反馈与跨模块演进方向 |
