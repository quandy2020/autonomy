# FAR Planner

FAR Planner 是 Autonomy 的平面全局路线规划器。它把障碍轮廓压缩成一张可跨请求保留的可见图，随着地图变化复核局部连接，输出带地图证据的路线。控制与执行层负责将路线转成运动，并用当前观测检查执行安全。

| 阅读目的 | 文档 |
|---|---|
| 查看源码入口、构建/测试命令、最终 AutoSim 数据和 PNG 索引 | [源码 README](../../planner/far_planner/README.md) |
| 查看 Apollo 风格分层、热路径优化、common/autolink/automsgs 复用和剩余功能边界 | [工程化说明](../../planner/far_planner/FAR_ENGINEERING.md) |
| 查看逐模块 FAR 对齐矩阵和参考目标结果 | [对齐矩阵](../../planner/far_planner/FAR_ALIGNMENT.md) |
| 了解为什么使用增量可见图，模块如何协作，数据从哪里进出 | [架构与数据流](architecture.md) |
| 理解碰撞校验、轮廓方向、投票、A* 和地形走廊 | [数学原理](mathematics.md) |
| 选择 FAR 插件、发起 GetPlan 请求、查看图和离线复现 | [使用手册](usage.md) |
| 查默认值、设置参数、定位无路与延迟问题 | [参数与调试](tuning.md) |
| 评估与 CMU 的差距、地面任务和家庭场景验收 | [对标与适配路线](roadmap.md) |

实现位于 [far_planner 源码目录](../../planner/far_planner/)，配置入口为 [planner.pb.txt](../../conf/planner.pb.txt)。这些文档描述当前 Autonomy 实现。上游设计与实验见 [FAR Planner 论文，IROS 2022](https://frc.ri.cmu.edu/~zhangji/publications/IROS_2022.pdf)。

视觉对照：

- tunnel 全局图 demo：`https://www.bilibili.com/video/BV1ig411T7hJ/`
- FAR 已知/未知环境 demo：`https://www.bilibili.com/video/BV1wg411M78B/`

对应本地结果图在 `workspace/Opt/far_planner_results/far_planner_video_style.png` 和
`far_planner_paper_method_and_graph.png`。
