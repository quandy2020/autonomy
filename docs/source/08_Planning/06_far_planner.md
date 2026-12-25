# FAR：增量可见性图规划器

FAR 不走栅格搜索。它从障碍轮廓提取顶点，在顶点之间建「互相可见」的边，路径由这些直线段
拼成。图随地图增量更新，不是每次规划重建，因此规划耗时与地图变化量相关，而不是与地图面积
相关。

FarPlanner 位于 `autonomy/planning/planner/far_planner/`，由 PlannerServer 持有并复用。
探索策略通过 `PathProvider` 查询路线、距离和图证据，不创建第二份规划图。

## 问题与适用场景

栅格规划的代价随面积增长：地图翻倍，可通行格数翻四倍，传播与搜索都变慢。而机器人实际遇到
的障碍数变化不大——走廊、房间、货架的总数是几十到几百。把几何抽象成图，把搜索从「每格
一次」变成「每个拐点一次」，是 FAR 的基本动机。代价是几何精度：图上的直线段假设障碍是
多边形，对任意形状的实体会退化。

| 场景 | 结论 | 理由 |
|---|---|---|
| 办公楼、工厂等结构化室内 | 首选 | 拐点数量有限，图上搜索极快 |
| 三维障碍（桌底、悬空货架） | 需要高度证据 | 二维投影无法证明净空，执行仍需三维校验 |
| 频繁变化的环境 | 适合 | 增量更新只重算受影响的边 |
| 非结构化、连续曲面地形 | 不适合 | 轮廓提取退化，顶点爆炸式增长 |
| 需要严格栅格内最优 | 不适合 | 图上的最短路不等于栅格最短路 |

## 数学原理

可见性图 $G=(V,E)$：$V$ 是障碍轮廓顶点与起终点的并集，$E$ 是满足可见性判定的顶点对。
边 $(u,v)$ 有效的条件有三条，全部满足才入图：

1. 线段 $\overline{uv}$ 不与任何障碍单元相交，且与障碍的距离不小于
   $r_{\text{robot}}+m_{\text{horizontal}}$；
2. 沿线段布置的地形圆柱（半径 `terrain_corridor_radius`）内，地面高差不超过
   `max_floor_step`；
3. 两个执行方向都通过上述检查——边是无向的，但机器人有朝向，倒着走和正着走的碰撞体不同。

路径即图上的最短路，边权为欧氏距离：

$$
d^*(s,t)=\min_{\pi\in\Pi_G(s,t)}\sum_{(u,v)\in\pi}\lVert u-v\rVert
$$

![FAR 可见性图](images/fig_far_visibility.png)

灰线是互相可见的顶点对，构成可通行图；粉线是图上取出的最短路由。注意边会绕开障碍块，
而不是穿过它——这正是可见性判定在起作用。

增量更新的意义在于 $E$ 的规模：一次全图重建是 $O(|V|^2)$ 次可见性判定，而地图变化只影响
变化区域附近的边。更新的做法是计算差分区域 `dirty_regions`，用边的包围盒空间索引查出受
影响的边，只对这些边重做判定。

| 操作 | 复杂度 | 触发条件 |
|---|---|---|
| 全图重建 | $O(\lvert V\rvert^2)$ 次可见性判定 | 位姿对齐变化、版本缺口、地图范围改变 |
| 增量更新 | 与 `dirty_regions` 面积和被影响边数相关 | 同一 epoch 内连续几何版本 |
| 单次查询 | 图上最短路，$O(\lvert E\rvert\log\lvert V\rvert)$ | 每次规划请求 |

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  M["/map Costmap"] --> MH["MapHandler 有界锁定复制"]
  MH --> MV["MapReadView"]
  MV --> DR["MapReader 比较变化 → dirty_regions"]
  DR --> CD["ContourDetector 提取轮廓顶点"]
  CD --> GU["GraphUpdater 增删顶点与边"]
  GU --> VG["VisibilityGraph"]
  VG --> QR["QueryRoute(start, goal)"]
  QR --> PE["Path + Evidence"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class QR entry
  class CD,GU,VG process
  class M,MH,MV,DR,PE data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`autonomy/map` 的源码、接口与消息保持原样。`MapHandler` 在原有 Costmap 锁内复制尺寸、
原点、分辨率和栅格，释放锁后生成消费者自己的 `MapReadView`。该视图是读取副本，不是另一套
权威建图模块。

二维投影用于路线连通性。`has_height_evidence=false` 明确说明该读取结果不能证明桌底净空、
机器人全身安全或地面支撑，执行必须使用原始三维观测。`footprint_inflated` 用于避免重复
施加机器人半径和水平安全裕度。

| 接口 | 名称 | 说明 |
|---|---|---|
| service | `/get_plan` | 原生路线查询，`automsgs::srvs::GetPlan` |
| action | `/compute_path_to_pose` | `planner_id` 填 `far_planner` 时走同一份图 |
| 输入 | `/map` | 占据栅格，二维投影的来源 |
| 输入 | 点云通道 | `terrain_cloud_channel`、`scan_cloud_channel`、`rgbd_cloud_channel` |
| 输出 | 路径与图证据 | 证据含 frame、map epoch、几何 revision、观测前缀 |

路径和证据从同一个锁定的图/地图快照复制，证据包括 frame、map epoch、图实际消费的几何
revision、两种传感器的观测前缀、恢复基线和恢复世代。`Evidence()` 只复制小型证据，不再为了
查询元数据复制全部顶点和边。几何版本就是已有图的版本，服务不会凭空生成一个额外 graph
version。

`evidence_only` 刷新真实地图读取源后返回当前图证据，不生成路径；它也不把源观测水位当作
融合回执。精确查询拒绝被占用的起点，不调用普通导航的 `MaybeSnapOccupiedStart`。服务不读取
`LastRoute()`，避免将另一请求的路径和元数据关联。

## 增量更新与版本

一次数据流为：已有地图锁定复制 → `MapReader` 比较变化 → `dirty_regions` → 轮廓顶点更新
→ 空间索引查询受影响边 → 重新校验并查询路线。

1. 位姿对齐发生变化时提高 `map_epoch`，清除旧图及空间索引。
2. 同一坐标世代内只有连续几何版本可以使用局部变化区域；跳过版本、缺少变化区域或地图范围
   改变时，全域复核当前与上一范围。
3. 变化区域外扩机器人半径、安全裕度及栅格误差范围。
4. 保留仍匹配的顶点 ID，移除失效顶点及其关联边，加入新轮廓顶点。
5. 用边包围盒空间索引查找受影响边，重新检查碰撞与 clearance。无向边必须在两个执行方向上
   都通过原有几何检查。
6. 保留被阻塞边的空间索引信息；障碍物移开时这些边仍会进入复验。
7. 将地图的实际观测前缀和恢复基线转交给图证据。

几何没有变化时也更新 `observation_cut`、`observation_baseline` 和
`observation_recovery_generation`。新观测已被融合并不一定改变障碍轮廓，因此不能只依靠
几何版本判断观测是否已进入规划图。

`dirty_regions` 描述相邻几何版本的差分。如果消费者最后应用 revision 1，下次收到 revision 3，
就不能只用 revision 3 相对 revision 2 的差分。`GraphUpdater` 在这种情况下复核所有保留边及
当前轮廓，包含仍被阻塞的边；匹配的顶点继续使用原 ID。`GraphUpdateStats.full_refresh`
记录全域更新，连续局部更新则保留空间索引查询，几何不变时只转交观测证据。

同一 epoch 内，frame、分辨率、膨胀语义、高度证据类型与网格对齐关系必须一致；改变这些契约
需要新 epoch。非有限或倒置的变化区域在修改图之前拒绝，已有有效图保留。图更新内部异常则清空
空间状态并暂停路线输出，后续成功更新重新建立图；不能继续用部分更新的图或旧自由空间授权
路线。

## 参数

参数定义在 `planning/proto/far_planner.proto`，全部为 `optional`，用于区分「未设置」与
「显式设为零」。下表给的是代码兜底值；`planner.pb.txt` 与 `system/conf/autonomy.pb.txt` 的
`far_planner` 段会覆盖其中几项，覆盖后的值才是实车跑的值。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `maximum_nodes` | uint32，4096 | 持久图节点上限 | 太小会提前停止建图，路线覆盖率下降 |
| `maximum_cells` | uint64，2000000 | 累计地图格数上限 | 大地图被截断，远端区域不可达 |
| `horizontal_margin` | double，代码 0.05 / 部署 0.15 | 额外水平净空，单位米 | 设为 0 时边贴障碍，定位误差会导致擦碰 |
| `robot_height` | double，未设置 | 平台高度，仅在高度证据存在时使用 | 乱填会让走廊判定失效 |
| `max_floor_step` | double，0.08 | 容许的地面高差 | 调大后边会跨过台阶；调小后坡道被判为不可通行 |
| `terrain_corridor_radius` | double，0.6 | 地形圆柱半径 | 0 会关闭地形门控，边可跨过地面断层 |
| `edge_deletion_votes` | uint32，1 | 删除边所需的连续阻塞观测次数 | 设为 1 时深度抖动会误删边；调大会让障碍消失后路线迟迟不恢复 |
| `edge_confirmation_votes` | uint32，1 | 建边所需的连续有效观测次数 | 调大可抑制深度闪烁，代价是建图变慢 |
| `momentum_distance` | double，0.5 | 复用上一条路径的位移阈值 | 0 关闭复用，每次请求都重算 |
| `momentum_threshold` | uint32，5 | 连续复用次数上限 | 过大时路径长期不更新，环境变化后仍走旧路 |
| `maximum_connections` | uint32，24 | 单顶点的最近邻连边数 | 设为 0 表示保留全连接，仅适合小场景 |
| `goal_adjust_radius` | double，2.0 | 目标落入障碍时的重投影半径 | 0 关闭重投影，目标被占时直接失败 |
| `allow_unknown` | bool，代码 false / 部署 true | 是否允许穿越未知区 | 打开后路线进入未建图区域，实车风险由命令门控兜底 |

## 使用指南

```bash
autolink service call /get_plan \\
  '{"start": {"pose": {"position": {"x": 0.0, "y": 0.0}}}, "goal": {"pose": {"position": {"x": 12.0, "y": 4.0}}}, "planner_id": "far_planner"}' \\
  --type automsgs.srvs.GetPlan.Request --timeout 5
```

只查图证据、不要路径，用于判断地图是否已进入规划图：

```bash
autolink channel info /map
autolink node info planner_server
```

排查路线不更新时，先看 `GraphUpdateStats.full_refresh`：连续为真说明每帧都在全图重建，
通常是位姿对齐在跳变或几何版本不连续。再看 `candidate_limit_reached`——它为真时采样不完整，
不能解释成「没有剩余可探索区域」。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 返回 `NO_ROUTE` 但地图看起来是通的 | 图未覆盖该区域，或顶点被 `maximum_nodes` 截断 | 提高上限，或检查 `dirty_regions` 是否生效 |
| 每帧全图重建 | 版本缺口、位姿对齐变化 | 检查上游地图的 revision 是否连续 |
| 路线穿过低矮空间 | 二维投影缺少高度证据 | 打开 `terrain_cloud_channel`，让地形门控生效 |
| 障碍移开后路线仍绕行 | `edge_deletion_votes` 过大 | 降到 1 到 2 |
| 路线抖动 | `edge_confirmation_votes` 过小 | 提高到 2 到 3 |

轮廓提取先把世界区域裁剪到当前地图，再转换为栅格下标，避免巨幅区域导致浮点转整数溢出。
邻域索引使用宽整数计算，越界点直接作为非自由区域。桶坐标使用有符号 64 位整数，转换之前
检查数值范围及矩形跨度；单条边的索引成员数最多为一百万。

## 小结

FAR 把规划从栅格搬到图上：顶点来自障碍轮廓，边来自可见性判定，代价是几何假设，收益是
增量更新与极快的查询。高度证据与命令门控是它的两条安全边界，缺一不可。

## 延伸阅读

- 栅格方案对照：[NavFn 规划器](03_navfn.md)
- 任意角度栅格方案：[Theta* 规划器](05_theta_star.md)
- 它读的那张只读栅格是什么样的：[观测契约与损失记账](../05_Framework/11_observation_contract.md)
- 探索任务如何使用图证据：[多传感器探索](../17_Tasks/08_multisensor_exploration.md)
- 三维执行校验：[SanD 执行安全](../09_Control/controller/08_sand_execution_safety.md)

接下来读：[TARE 探索规划](07_tare_exploration.md)。
