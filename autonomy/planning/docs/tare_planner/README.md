# TARE Planner

Autonomy 的 TARE Planner 为地面机器人生成探索观测候选、安排访问顺序，并通过实测证据确认覆盖。任务会话负责执行和完成判定，FAR 负责可通行路径及其证据。点到点请求可使用 PlannerServer 中的 tare_planner 插件，持续探索由探索任务入口启动。

本文档以当前 Autonomy 源码为准。开源对照基线是本地 TARE checkout 的提交 8313dfe，目录为 autonomous_exploration_development_environment/src/tare_planner/src/tare_planner。算法和运行态差异见路线图。参数示例用于说明字段关系，机器人部署数值以实际标定和运行环境为准。

## 阅读顺序

1. [架构、设计动机与数据流](architecture.md)
2. [数学原理和当前算法规则](mathematics.md)
3. [参数含义、约束与配置归属](parameters.md)
4. [接入、调参和故障定位](tuning.md)
5. [上游对齐 TODO、优化与验收](roadmap.md)

源码入口见 [TARE Planner 源码说明](../../planner/tare_planner/README.md) 和 [探索会话](../../../task/exploration/exploration_session.cpp)。可通行性与路线参数见 [FAR Planner 文档](../far_planner/README.md)。
