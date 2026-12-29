# 架构

[概述](../README.md) · [命名](naming.md) · [算法](algorithm.md) · [数据流](dataflow.md) · [接口](../api/interfaces.md) · [使用](usage.md) · [对齐](../alignment.md)

FAR 按论文层次组织：感知与地形建模、轮廓、动态可见图、路径搜索、执行接口。native 层只做接入、会话隔离和 PlannerServer 契约。距离、线段相交、点在多边形内、凸包、clamp、符号函数复用 `autonomy/common/math`。

## 层次

```mermaid
flowchart TB
  subgraph exec [执行接口]
    PS[PlannerServer / TARE]
    FP[FarPlanner]
    VIS[PlannerVisualizer]
  end

  subgraph session [会话]
    RP[FarRoutePlanner]
    ENC[RouteEncoder]
  end

  subgraph algo [FAR 算法核]
    SC[Scheduler]
    MH[MapHandler]
    SH[ScanHandler]
    CD[ContourDetector]
    CG[ContourGraph]
    DG[DynamicGraph]
    GP[GraphPlanner]
    GM[GraphMessenger]
  end

  subgraph io [感知接入]
    CR[CostmapReader]
    TI[TerrainIngress]
    OB[ScanHandlerAdapter / OdometryAdapter / CommandAdapter]
    PUB[GraphPublisher / BoundaryPublisher]
  end

  PS --> FP
  FP --> CR
  FP --> RP
  RP --> OB
  RP --> TI
  RP --> SC
  SC --> MH
  SC --> SH
  SC --> CD
  SC --> CG
  SC --> DG
  SC --> GP
  SC --> GM
  RP --> ENC
  RP --> PUB
  FP --> VIS
```

## 各层职责

| 层 | 目录 / 类型 | 职责 |
| --- | --- | --- |
| 执行接口 | `FarPlanner` | 读取地图、校验请求、提交路径；探索与普通导航共用同一会话 |
| 会话 | `FarRoutePlanner` | 持有 `Scheduler`、观测缓存、图快照和指标；串行化更新与查询 |
| 感知接入 | `perception/` | Costmap 复制、点云订阅、odom、控制命令、occupancy 到地形云转换、图与边界发布 |
| 地形建模 | `MapHandler`、`ScanHandler` | 周围障碍与自由空间、局部地形、动态障碍 |
| 轮廓 | `ContourDetector`、`ContourGraph` | 从周围障碍云提取轮廓并匹配导航顶点 |
| 可见图 | `DynamicGraph`、`GraphMessenger` | 增删顶点与边、投票、图编码与导入 |
| 路径搜索 | `GraphPlanner` | 目标接入、可通行性、free-nav / attemptable、动量路径 |
| 路径编码 | `RouteEncoder` | 将 FAR 节点路径写成 native `FarRoute` 折线 |
| 可视化 | `PlannerVisualizer`、`DPVisualizer` | 前者向 Autoviz 发布图快照；后者保留原版 marker 组装，不创建 ROS publisher |

## 模块边界

- `FarPlanner` 不直接调用 `ContourDetector` 或 `DynamicGraph`。
- `Scheduler` 不依赖 `GridMap`。occupancy 地图由 `TerrainIngress` 转成 FAR 强度编码点云。
- `PlannerVisualizer` 只消费已完成的 `Graph` 与 `PolygonArray` 快照，不参与边准入或运动安全。
- `GraphMessenger` 负责图编码；是否发布由 `GraphPublisher` 根据 `robot_vgraph_channel` 决定。
- 局部导航边界由 `BoundaryPublisher` 在 `is_pub_boundary=true` 时发布。
- 执行安全由后续命令门控负责。规划器输出二维连通路径。

## 运行时隔离

原版 FAR 使用进程内静态状态，包括 `FARUtil`、`DynamicGraph`、`ContourGraph` 和 `MapHandler`。native 将 `FARUtil` 改名为 `PlannerContext`：每个 `Scheduler` 持有一份实例，进入运行时时由 `PlannerContext::Bind` 选中。点云、几何、表面方向和节点查询分别收进 `CloudOperations`、`Geometry`、`SurfaceDirection`、`NodeQuery`。native 服务可以同时构造多个 `FarPlanner` 实例。

`StaticSnapshot` 在实例切换时保存并恢复 `DynamicGraph`、`ContourGraph` 和 `MapHandler` 的静态量。`Scheduler` 通过 `RuntimeGuard` 进入运行时。进程级递归锁保证同一时刻只有一个 FAR 实例占用这些静态状态。

## 调度差异

原版 FAR 以约 2.5 Hz 运行 `MainLoopCallBack` 与 `PlanningCallBack`。native 在点云和 odom 回调里立即接入观测；地图就绪后回调还会调用 `UpdateGraph`。`QueryRoute` 再调用 `Update` 与 `CreateRoute`。路径搜索由 PlannerServer 请求触发。

轮廓提取、可见图更新与路径搜索见 [算法流程](algorithm.md)。模块与原版的逐项对照见 [对齐](../alignment.md)。一次请求的逐步顺序见 [数据流](dataflow.md)。
