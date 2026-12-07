# 架构与数据流

## 设计动机

探索中的地图会持续变化。一条跨过走廊的可见边可能在门口出现障碍后失效，也可能在门打开后恢复。用栅格逐次搜索可以覆盖细粒度几何，但相邻查询往往重复处理相同区域。FAR 将障碍边界压缩为轮廓顶点，再把预先校验的直线连接保存下来。新观测到来时复用未受影响的连接，搜索主要处理稀疏图和临时起终点。上游采用局部更新、全局复用的动态可见图，并允许在部分已知环境中进行尝试式规划。[FAR Planner 论文](https://frc.ri.cmu.edu/~zhangji/publications/IROS_2022.pdf)

Autonomy 将这一思路接到带版本的地图视图和原生规划服务。收益取决于图的规模、地图变化范围和几何校验成本。轮廓采样、连接数上限和端点接入规则都会影响图的连通性，因此默认分支保留独立的栅格回退。探索策略决定去哪里，FAR 为候选目标提供路线；房间和物体标注可以参与上层目标排序，图更新消费几何输入。

## 模块与职责

| 模块 | 职责 |
|---|---|
| `PlannerServer`、`FarPlanner` | 管理插件实例、获取地图、校验请求坐标系和状态，发布原生路径与图证据 |
| `MapHandler`、`MapReader` | 在 Costmap 锁内复制数据，锁外构造不可变 `MapReadView`，计算几何版本和脏区；集成方也可注入地图视图 |
| `ScanHandler` | 可选订阅 `PointCloud2`，解码与去重，维护局部体素并提供占用平面投影 |
| `FarRoutePlanner` | 持有地图、图、更新器和搜索器；在锁下取得同一地图、图和配置快照，搜索在锁外进行 |
| `GraphUpdater`、`ContourPolygonExtractor`、`ContourDetector` | 提取轮廓并关联顶点，使用空间索引定位受影响的边，维护保留边和候选连接 |
| `EdgeValidator`、`EdgeAdmission`、`DynamicGraph`、`TerrainPlanner` | 校验栅格、轮廓方向和地形，维护边与前沿的投票、近邻集合和路线走廊 |
| `GraphPlanner` | 临时接入起终点，验证并复用近期路线，执行带欧氏启发式的 A*，输出时省略凹点，必要时走栅格回退或报告部分路线 |
| `PlannerVisualizer`、`GraphMsger` | 分别生成原生 MarkerArray 和离线图文本，供观察与分析 |

## 输入与输出

```mermaid
flowchart LR
    M[Costmap 或地图所有者] --> V[MapReadView]
    C[PointCloud2 可选] --> S[ScanHandler]
    S --> U[GraphUpdater]
    V --> U
    U --> G[持久可见图]
    Q[PlannerServer 路线请求] --> P[FarPlanner]
    P --> V
    P --> R[GraphPlanner]
    V --> R
    G --> R
    R --> O[Path 与 GraphEvidence]
    G --> A[MarkerArray / 离线图]
    O --> B[导航与探索]
```

| 边界 | 契约 |
|---|---|
| 主地图 | `MapReadView` 持有网格、frame、epoch、几何 revision、脏区和观测证据。输入的足迹膨胀语义和高度证据标记决定几何校验方式 |
| 可选点云 | `automsgs::msgs::sensor_msgs::PointCloud2`，使用有效的 XYZ 字段。点云平面占用在轮廓提取时叠加，主地图仍由地图所有者管理 |
| 请求 | 原生 `GetPlan::Request`，起终点为同一地图 frame 中的 `PoseStamped`。请求 id 与插件 id 用于关联回复 |
| 结果 | `GetPlan::Response` 包含状态、`nav_msgs::Path`、米制长度、回退标志和 `GraphEvidence`。普通规划插件也输出同一格式的 `Path` |
| 可视化 | `/far_planner/visibility_graph` 发布 `visualization_msgs::MarkerArray`；图文件由离线探针导出 |

## 更新与查询时序

1. 请求进入已有的 FAR 实例，读取或注入地图视图。普通路线查询同时提供机器人起点，纯证据请求采用仅地图更新入口。
2. 对齐世代 `map_epoch` 改变时重建图。同世代中须保持 frame、分辨率、栅格对齐关系、膨胀语义及高度证据类型。拒绝过期版本。
3. 连续几何版本可使用 `dirty_regions`，变更范围外扩后重新提取轮廓、复用匹配顶点 ID 及复核相交边。地图范围变化、版本跳跃或变化区域缺失时扩大复核范围。图更新失败后暂停发布可用快照，等待下一次成功更新。
4. 几何不变时可仅更新观测前缀或复核待确认边。点云变化会触发下一次地图更新的复核，即使上游几何 revision 未变。规划器在私有地图副本叠加临时占用，图搜索与栅格回退使用同一副本。内部观测版本可推进，上游地图 revision 和融合前缀保持原始语义。
5. 查询共享配套的只读几何校验器，复用距离场；栅格回退也借用这份距离场。图采用写时复制，更新期间的查询可继续使用已持有的旧图。原生接口提交前再比对版本和观测证据，避免跨版本返回。
6. 探索通过 `FarPathProvider` 或原生 `NativeFarPathProvider` 访问同一图所有者。原生客户端校验请求 id、frame、端点、长度和证据，通信故障单独上报。

`geometry_revision` 表示图消费的地图几何版本。`observation_cut` 保存已纳入的各传感器前缀，`observation_baseline` 和恢复世代描述恢复边界。`observation_watermark` 用于诊断。几何没有改变时仍可能消费了新观测，因此探索完成判断须检查前缀与独立的覆盖条件。

`Path` 是平面几何结果。桌底净空、运动约束、地面支撑和动态物体都要由相应的感知与执行检查确认。部分路线只提供可达方向；图到达容量上限和单次无路均不足以证明探索完成。
