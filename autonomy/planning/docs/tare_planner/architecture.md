# TARE 架构与数据流

## 设计动机

- **分层覆盖**。近场用密集位置和航向采样，解决同一区域内如何补足观测。远场选区域代表点，解决下一次向哪个区域移动。这使全局路线的规模与区域代表数量相关。
- **路径所有权统一**。探索算法提出候选位姿，FAR 计算有方向的路径和成本，可行性证据来自同一地图版本。跨区域访问顺序由真实路线决定，终端运动仍经过导航控制与执行防护。
- **覆盖以实测为准**。预测用于分配工作，实测用于消除工作。每轮选择、导航到达和观测确认可以独立诊断，局部视点丢失或地图对齐改变时能撤销失效证据。
- **运行时职责隔离**。Autolink 与 automsgs 承担 I/O，任务层处理启动、暂停、取消、返航及保存，规划库保留可独立调用的算法。

## 模块与所有权

| 所属 | 责任 | 关键实现 |
|---|---|---|
| 传感器、定位与地图 | 实际深度或 LiDAR 输入、与采集时间匹配的位姿、平面网格和可选实测三维占用 | [Native RGB-D 集成](../../../task/exploration/integration/native_rgbd_platform.cpp)、[观测融合](../../../task/exploration/integration/native_observation_mapper.cpp) |
| 探索任务会话 | 已处理观测前缀、活动目标版本、观测回执、完成及恢复 | [ExplorationSession](../../../task/exploration/exploration_session.cpp) |
| TARE 覆盖算法 | 生成前沿与表面要求，估计视点增益，进行局部和全局选择 | [frontier](../../planner/tare_planner/frontier/)、[coverage](../../planner/tare_planner/coverage/)、[viewpoint](../../planner/tare_planner/viewpoint/)、[strategy](../../planner/tare_planner/strategy/) |
| TARE 路线排序 | 使用 FAR 给出的有向弧计算可行访问序列，维护前瞻及关键位姿账本 | [routing](../../planner/tare_planner/routing/) |
| PlannerServer / FAR | 提供路径、长度、地图证据和已验证的路段 | [PlannerServer](../../planner_server.cpp)、[FAR 路线实现](../../planner/far_planner/route_planner.hpp) |
| 导航执行 | 提交任务动作，控制运动，返回到达、取消或失败 | [导航分发](../../../task/exploration/integration/navigation_dispatcher.cpp) |

PlannerServer 的 tare_planner 点到点插件复用已配置的 FAR 路线所有者。任务侧使用 [NativeFarPathProvider](../../../task/exploration/integration/native_far_path_provider.hpp) 获取路线，探索由 Start 启动，Select、Adapt、Observe、Return 和 Save 均由任务侧驱动。开源 TARE 的 ROS 驱动、话题和可视化组件属于上游运行时，Autonomy 的算法移植沿用本仓库的运行接口。

## 运行数据流

~~~mermaid
flowchart LR
    A["深度或 LiDAR 与采集位姿"] --> B["地图融合与版本化观测"]
    B --> C["实测网格和三维占用"]
    B --> E["观测匹配与覆盖回执"]
    C --> D["前沿和表面要求"]
    D --> F["覆盖台账"]
    E --> F
    F --> G["视点采样、局部选集与区域代表"]
    C --> G
    G --> H["FAR 路线查询与有向成本"]
    H --> I["访问排序、目标适配和前瞻"]
    I --> J["导航执行"]
    J --> A
    F --> K["有限观测前缀与完成确认"]
    H --> K
    K --> L["返航与地图保存"]
~~~

1. **融合**。实际观测及其时间绑定的定位支撑生成 MapReadView。平面网格提供占用和地板等信息。可选的 ObservedVolumeView 由同坐标系、同地图纪元和几何版本的稀疏测量组成，省略体素视为未知。
2. **建立工作集**。产生前沿和表面 CoverageUnit，用空间索引及类型构造稳定 ID。任务边界采用闭合包含区域和闭合禁区。地图变化会重开受影响的要求，走出滚动窗口本身不构成已观察证据。
3. **选择观测**。ViewpointSampler 按当前位置和可达性检查枚举网格及航向。传感器预测产生候选增益。Strategy 为近场构造一个局部访问集，为远场择优生成区域代表；必要时让到期前沿获得公平机会。
4. **计算路线并执行**。VisitOrderOptimizer 对候选对调用 FAR，再按有向成本排序。任务会话保留已取得的路线及版本证明，适配可执行位姿并选择前瞻点。中间前瞻到达只推进导航；实测终点和要求航向成立后才进入观测确认。
5. **确认观测及完成**。CoverageEvaluator 用有效传感器射线匹配要求，CoverageState 更新真实质量。完成判定还要求前沿、重访和区域状态收敛，完成与几何版本兼容的搜索，以及地图和路线所有者对确定观测前缀提供证明。返航和保存分别报告结果。

## 输入、输出与排障关联键

| 接口 | 输入 | 输出 |
|---|---|---|
| 选点 | 当前位置、返航点、MapReadView、覆盖台账、当前传感能力 | 局部和全局探索路线、可选 ObservationGoal、扫查和取消状态 |
| 路线 | 被查询的起终点与任务几何约束 | FAR 路线、长度、版本证明或明确失败 |
| 运动反馈 | 实测位置与航向、导航回执 | 中间点进度、终点到达或执行失败 |
| 覆盖和任务结果 | 实测观测、地图/图融合前缀、扫查证明 | 覆盖增益、待处理工作、探索/返航/保存结果 |

排查一次决策时，应同时记录世界坐标系、地图纪元、几何版本、目标 ID/版本与各来源观测序号。路线证据、地图和观测对不上时，先恢复一致性。算法参数见[参数词典](parameters.md)，实操见[调参手册](tuning.md)。
