# FAR Planner

FAR Planner 是 Autonomy 的平面全局路线规划器。它把障碍轮廓压缩成一张可跨请求保留的可见图，随着地图变化复核局部连接，输出带地图证据的路线。控制与执行层负责将路线转成运动，并用当前观测检查执行安全。

| 阅读目的 | 文档 |
|---|---|
| 了解为什么使用增量可见图，模块如何协作，数据从哪里进出 | [架构与数据流](architecture.md) |
| 理解碰撞校验、轮廓方向、投票、Dijkstra 和地形走廊 | [数学原理](mathematics.md) |
| 选择 FAR 插件、发起 GetPlan 请求、查看图和离线复现 | [使用手册](usage.md) |
| 查默认值、设置参数、定位无路与延迟问题 | [参数与调试](tuning.md) |
| 评估与 CMU 的差距、地面任务和家庭场景验收 | [对标与适配路线](roadmap.md) |

实现位于 [far_planner 源码目录](../../planner/far_planner/)，配置入口为 [planner.pb.txt](../../conf/planner.pb.txt)。这些文档描述当前 Autonomy 实现。上游设计与实验见 [FAR Planner 论文，IROS 2022](https://frc.ri.cmu.edu/~zhangji/publications/IROS_2022.pdf)。
