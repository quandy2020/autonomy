# 移动机器人多模态预测模块（`autonomy/prediction`）

本目录记录 [`autonomy/prediction/`](../) 的设计动机、模块架构、算法流程、与 [`autonomy/planning/behavior`](../../planning/behavior/) 的协同契约及使用方式。该模块无 ROS 依赖，配置参数由纯 `proto3` 的 [`prediction_options.proto`](../proto/prediction_options.proto) 定义，运行时状态采用原生 C++ `struct`（[`prediction_types.hpp`](../common/prediction_types.hpp)），动态主体与可视化消息直接复用 `automsgs`（`nav_msgs::Agents`、`visualization_msgs::MarkerArray`）。

## 设计动机与问题背景

上游感知跟踪器（激光雷达聚类、视觉 3D 检测、仿真真值等）直接输出的动态障碍列表往往存在四类工程痛点，无法直接喂给 EPSILON + MARC 交互行为规划器：

1. **速度噪声与瞬时毛刺**：跟踪器在目标遮挡恢复或关联跳变时容易产生极端速度尖峰（如 20–50 m/s），若直接进入 `PomdpPlanner` 会导致所有候选分支在扫掠碰撞检测中误判不可行而触发急停。
2. **缺少多模态意图假设**：单模态匀速外推无法表达行人在路口/窄道处“直行、左切、右切、减速礼让”等多种可能意图，使 MARC 无法发挥风险感知应急分支优势。
3. **跨周期契约脆弱**：`behavior::BeliefFilter` 依赖**唯一正整数 `Agent::id`、单调递增时间戳、以及跨周期固定的模式下标顺序**；缺少统一管理层极易引发 ID 冲突、时间戳乱序或模式顺序抖动。
4. **感知断流静默失效风险**：当感知节点卡顿或掉线时，若下游直接收到空列表会被误认为“前方完全无障”，必须由预测层显式执行超时健康检查（`IsHealthy`）并拒绝输出过期快照。

`autonomy/prediction` 正是为了解决上述四类问题，在感知层与行为决策层之间建立**高可靠、低延迟、无循环依赖**的多模态意图预测中间层。

## 文档导航

| 文档 | 内容 |
| --- | --- |
| [模块架构与目录设计](architecture.md) | `common/` `container/` `evaluator/` `predictor/` `pipeline/` 分层职责、依赖边界与线程安全 |
| [算法流程与数学模型](algorithm.md) | 端到端流水线图、伪代码、速度滤波与毛刺钳位、上下文意图打分、多模态速度扇生成与健康契约 |
| [使用方式、参数表与验证](usage.md) | `PredictionOptions` 全字段表、与 `behavior::Navigation::Snapshot` 接线、`autoviz` 可视化与测试命令 |
