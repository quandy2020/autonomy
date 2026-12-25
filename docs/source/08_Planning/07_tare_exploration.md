# TARE 探索规划

探索要回答两个连在一起的问题：**下一步去哪看**、**看完怎么走**。TARE 负责前半个——从已测地图里找出
还没看过的地方，给每个候选位姿估一个「能多看多少」，选出近场的一小组和远场的一个代表点；后半个由
FAR 提供，它给出带方向的路线与长度。

TARE 是 PlannerServer 的插件（`tare_planner`、`tare_explorer`、`TareExplorerPlanner` 三个 id 都解析到
`TarePlanner`），但持续探索不由插件驱动：它由探索任务会话启动，会话按
`Select → Adapt → Observe → Return → Save` 推进。

![滚动窗口、前沿三条件、两层选点与有向排序](images/fig_tare_exploration.png)

四格是算法主干：左上滚动窗口的环形索引与射线遍历，其右前沿的三个并行条件，再右是近场与远场
两层选点，最后是有向排序。下面两块是落地时最先撞到的两堵墙：装配期的硬校验（不过就抛异常）与
所有权边界（路径归 FAR、完成判定归会话）。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| 未知室内环境全覆盖探索 | 适用 | 前沿与表面两类要求同时推进，避免只看边界不看地面 |
| 已知区域的巡检补盲 | 适用 | 覆盖台账按实测质量算，可以只补漏 |
| 只需要「走到某个已知点」 | 不必用 | 直接用 NavFn 或 FAR 点对点 |
| 需要精确最优访问顺序 | 不保证 | 候选多时用贪心，最多再叠一次有向 2-opt |
| 动态障碍频繁变化 | 需自行兜底 | 地图变化会重开要求，但入口不管重规划策略 |

它和栅格规划器的分工不同：栅格规划器在**已知**代价地图上找一条路；TARE 决定**去看哪里**，路仍要别人算。

## 与 FAR 的分工

| 归属 | 负责 | 不负责 |
|---|---|---|
| TARE | 前沿与表面要求、视点增益估计、局部选集、区域代表 | 有向路径、长度、通行证据 |
| FAR | 有向弧、弧长、图版本证据、已验证路段 | 看哪里更有价值 |
| 探索会话 | 启动/暂停/取消/返航/保存、观测回执、完成判定 | 选点算法本身 |

配置上有一条硬约束：`tare_planner.far_planner_id`（缺省 `far_planner`）指向的插件必须以 `FarPlanner`
类型注册，否则 TARE 拿不到路线。插件内部持有一个 FAR 实例并复用它的图，不会建第二份。

## 算法

### 滚动体素与射线遍历

地图是滑动的三维体素窗。设体素边长 $\delta$、世界原点 $o$、逻辑索引 $i$，体素中心为

$$
c(i) = o + \delta\left(i + \tfrac{1}{2}\right)
$$

物理槽用环形索引保存，逻辑索引 $i$ 对应的物理槽是 $(i + b) \bmod N$；逻辑坐标整体移动 $s$ 后，偏置更新为
$b \leftarrow (b - s) \bmod N$，新进入窗口的槽一律清为未知。这样滑动只需要改一个偏置，不必搬运数据。

占用更新先登记整批射线端点，再做三维遍历。对轴 $j$，端点与原点在该轴上的索引增量记为 $\Delta_j$，
则首次跨格时刻与跨格步长都是 $1/|\Delta_j|$；每轮前进「下一个跨格时刻最小」的那个轴，平局顺序固定为
$z \to y \to x$。遇到首个占用体素即停止，其后不再释放空间——这条保证墙后的未知不会被误标成自由。

### 前沿与表面

三维前沿需要**同时**满足三条，任一不满足就不算候选：

1. 体素本身未知，且 XY 四邻域里至少有一个自由体素；
2. 其上、下两个邻接体素都不是自由体素；
3. 至少有两个候选邻点满足 XY 距离 $\le \delta$ 且高度差 $\delta < |\Delta z| < 5\delta$。

第 2 条排除「悬空薄片」，第 3 条要求前沿贴在竖直结构上——两者合起来把地面上零散的未知噪点挡在外面。

筛选后的点集按三维欧氏距离聚类：两点距离 $\le \tau$ 即建边，连通分量含传递连接，再按
`min_frontier_cluster_size` 过滤。三维簇另有 10 000 点上限。缺三维体积时退化为二维：用自由格的
四邻域生成未知边界，按二维距离聚类；有体积但版本对不上时，三维前沿直接返回空——宁可这一轮不选，
也不用错版本的地图去选。

表面要求走另一路：只对「占用体素与显式自由体素相邻」的面建要求，每面面积 $\delta^2$，用来记录地面与
墙面还有多少没看。

### 视点可见性与 LiDAR 深度缓冲

候选视点是地面位姿 $(x, y, \psi)$，预测时用所在栅格的地板高度把目标换到候选地板基准，再叠传感器外参。

LiDAR 路径的深度缓冲是球面网格，固定 $180 \times 12$ 格：设相对位移 $d$、$r = \lVert d \rVert$，方位角 $\varphi$、
天顶角 $\theta = \arccos(d_z / r)$，则

$$
\text{col} = \mathrm{round}\left(\frac{180\varphi/\pi + 180}{2}\right), \qquad
\text{row} = \mathrm{round}\left(\frac{180\theta/\pi - 78}{2}\right)
$$

每格记录最近距离 $D$。查询时若 $r < D + \varepsilon$ 就判为可见，$\varepsilon$ 当前取 0.3 m。邻域半径按
$\lceil (2\delta / r) \cdot 180/\pi / 2 \rceil$ 再整除 2 得到，行列在有效范围内裁剪。落在网格角度范围外的
目标不由此判定，仍交给原生波束与地图检查。

### 质量归一化与两层选点

每一项要求都有「预测能看多少」的质量 $q$ 与「最多算多少」的参考值 $q^{*}$，归一化后

$$
Q(q) = \min\left(1,\ \frac{q}{q^{*}}\right)
$$

同一来源对同一要求的重复预测取最大值，然后按三种方式累加：

| 情形 | 合并方式 |
|---|---|
| 任意来源即可 | 取各传感器最大值；基线是实测质量与已选预测质量的较大者 |
| 要求独立来源 | 各必需来源的正增量分别算，再对这些来源取平均 |
| 统一加权 | 每项增量乘面积与任务权重，再除该类参考尺度（前沿、表面、方向各有各的尺度） |

候选效用是边际增益除以预计耗时：

$$
U = \frac{\Delta \text{gain}}{t_{\text{trans}} + t_{\text{rot}} + t_{\text{obs}} + \epsilon}
$$

$\epsilon$ 是极小的正数，只用来避免除零。局部选集先保留必要的公平工作（到期没被照顾的要求），
再按当前边际增益选点；给定最佳效用 $U_{\max}$ 与比例 $\rho$，只有 $U \ge \rho U_{\max}$ 的候选进入
种子化多样化的候选池，每次选点后重算剩余增益。

远场不逐点比，而是把地图切成区域、给每个区域挑一个代表点。这样全局路线的规模与「区域个数」相关，
而不是与「体素个数」相关。

### 有向排序、前瞻与完成

两个观测位姿之间是有向弧，$i \to j$ 的估计用时为

$$
t_{ij} = \frac{L_{ij}}{v} + \frac{\lvert \mathrm{wrap}(\psi_j - \psi_i) \rvert}{\omega}
$$

$L_{ij}$ 由 FAR 给出，而且是**有向的**：$i \to j$ 与 $j \to i$ 可能不是同一条路，长度也不同。访问总时间还要
加上每个位姿的驻留时长；需要返航时，最后一点到 home 的弧也纳入检查。候选少时用有向 Held–Karp
求精确解，候选多时退回贪心，可再叠加有向 2-opt。缺有效成本的路段直接排除——结果里只会有「有证据
能走」的访问。

前瞻沿已验证路径累计折线弧长，按 `lookahead_distance_m` 选中间执行点，可用同版本的三维视线证据
收紧。中间点到达只推进导航，不算观测完成；实测到达终点且要求航向成立后才进入观测确认。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["深度 / LiDAR + 位姿"] -->|观测| B["融合与版本化观测"]
  B -->|网格| C["实测网格与三维占用"]
  B -->|回执| E["观测匹配与覆盖回执"]
  C -->|体素| D["前沿与表面要求"]
  D -->|要求| F["覆盖台账"]
  E --> F
  F -->|候选| G["视点采样与两层选点"]
  C --> G
  G -->|视点| H["FAR 路线查询"]
  H -->|路线| I["有向排序与前瞻"]
  I -->|目标| J["导航执行"]
  J -->|新观测| A
  F -->|齐| K["完成确认"]
  H --> K
  K -->|完成 / 到期| L["返航与保存"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D,I,J process
  class A,B,C,E,F,G,H,K,L data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

1. **融合**：实测观测与时间绑定的定位支撑生成只读地图视图；平面网格给占用与地板，可选的稀疏三维
   体积给竖直结构。
2. **建工作集**：生成前沿与表面要求，按空间索引与类型给稳定 ID；任务边界是闭合包含区，禁区是闭合
   排除区。地图变化会重开受影响的要求。
3. **选观测**：按当前位置与可达性枚举网格与航向，预测增益，本地选集加区域代表。
4. **算路并执行**：对有向候选对查询 FAR，按有向成本排序，取路线与版本证明，适配可执行位姿与前瞻点。
5. **确认并收尾**：实测射线匹配要求、更新真实质量；完成判定还要求前沿、重访与区域状态收敛，
   地图与图覆盖请求前缀，几何版本兼容。返航与保存各自报结果。


| 接口 | 输入 | 输出 |
|---|---|---|
| 选点 | 当前位置、返航点、地图视图、覆盖台账、当前传感能力 | 局部与全局探索路线、可选观测目标、扫查与取消状态 |
| 路线 | 起终点与任务几何约束 | FAR 路线、长度、版本证明或明确失败 |
| 运动反馈 | 实测位置与航向、导航回执 | 中间点进度、终点到达或执行失败 |
| 覆盖与结果 | 实测观测、地图与图前缀、扫查证明 | 覆盖增益、待处理工作、探索/返航/保存结果 |

排查一次决策要同时记下：世界坐标系、地图纪元、几何版本、目标 ID 与版本、各来源的观测序号。
这五项对不上时先恢复一致性，再谈调参。

## 参数

参数分三处：PlannerServer 的 TextFormat（`planner.pb.txt` 里注册插件与 `far_planner_id`）、任务平台 YAML
（通道、坐标系、地图范围、轮廓、预算）、共享探索 JSON（算法参数本体）。

### 选点与排序

| 参数 | 类型与有效范围 | 作用 | 调错的后果 |
|---|---|---|---|
| `grid_cell_size_m` | double，> 0 | 全局区域边长 | 调小则区域数与路线规模一起涨 |
| `grid_nearby_radius` | int，> 0 | 局部半径 = 该值 × `grid_cell_size_m` | 与边长联动，单独改会跳档 |
| `viewpoint_resolution_m` | double，> 0 | 粗采样 XY 间距 | 调细预测工作量按面积增长 |
| `viewpoint_yaw_samples` | int，1–360 | 每个位置的航向采样数 | 调大预测变慢，调小可能漏掉窄缝 |
| `collision_radius_m` | double，> 0 | 机器人平面足迹半径 | 必须与 YAML 的 `robot_radius` 一致 |
| `use_frontier_points` | bool | 前沿是否进入权威覆盖要求 | 省略即 false，表现为「只扫面不找边」 |
| `min_frontier_cluster_size` | int，> 0 | 接纳前沿的最少点数 | 调大丢小簇（门框、桌脚） |
| `frontier_cluster_tolerance_m` | double，> 0，缺省 1.0 | 前沿聚类容差 | 调大把相邻簇粘成一个 |
| `minimum_incremental_surface_gain` / `…_frontier_gain` | double，[0, 1]，缺省 0.01 | 局部接纳阈值 | 调高则大量候选被判「不值得去」 |
| `local_diversification_ratio` | double，(0, 1]，缺省 0.9 | 近优候选池比例 | 调到 1 等于关闭多样化 |
| `local_diversification_seed` | uint64，缺省 0 | 多样化种子 | 固定种子可复现，换种子结果会变 |
| `local_path_optimization_iters` | int，0–64 | 本地选集尝试数 | 0 也会试 1 次；调大增加路径查询开销 |
| `tsp_exact_max_nodes` | int，1–18 | 精确排序的最大候选数 | 调大指数级变慢 |
| `tsp_use_two_opt` | bool | 大序列是否做有向反转改进 | 打开需要更多有效有向路段 |
| `keypose_spacing_m` | double，> 0，**必填** | 实测位姿账本的最小保留间距 | 省略即 0，装配期直接抛异常 |
| `lookahead_distance_m` | double，> 0，**必填** | 路径前瞻弧长 | 同上 |
| `at_home_dist_m` | double，> 0，**必填** | 返航判定距离 | 同上 |
| `use_momentum` / `momentum_dist_m` | bool / double，启用时 > 0 | 远程迁移的方向偏好 | 打开但不给距离会被拒 |
| `momentum_thred` / `far_path_momentum_thred` | int，≥ 0 | 偏好的激活与释放计数 | 都设 0 等于永不激活 |

### 几何、传感器与证据

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `map_frame` | string，可选 | 坐标系一致性声明 | 填了却与平台 `navigation_frame` 不一致时证据被拒 |
| `depth_min_m` / `depth_max_m` / `depth_stride` | double / double / int，非零时生效 | 深度范围与步长 | 与 YAML 标定不一致时视点全被过滤 |
| `camera_height_m` / `ground_height_tol_m` / `costmap_resolution_m` | double，非零时生效 | 外参高度、地板跨度、实测分辨率 | 与实际不符时净空判断整体偏移 |
| `sensor_range_m` | double，0 表示用平台值 | 限制输入与远端预测 | 大于标定深度上限时越界点被当作有效 |
| `use_line_of_sight_lookahead` | bool | 是否用同版本视线证据收紧前瞻 | 关掉后前瞻可能落在遮挡后 |
| `use_terrain_height` | bool | 是否启用基于实测地板与三维体积的净空约束 | 关掉后低矮障碍可能被跨过 |
| `viewpoint_num_x` / `_y` / `_z` | int；`viewpoint_resolution_z_m` 为 double | 三维视点场分配 | 启用相关功能时给 0 或负值会让视点场为空 |
| `observation_valid_for` | YAML double，(0, 5] 秒，0.75 | 观测有效期 | 超过 5 会被校验拒绝 |
| `mapping_resolution` / `mapping_maximum_voxels` | YAML double / int | 实测地图体素边长与分配上限 | 上限过小时地图被截断 |

### 硬上限与保留字段

| 项 | 值 | 来源 |
|---|---|---|
| 全局视图数 | 128 | 装配时写死 |
| 路线节点数 | 128 | 装配时写死 |
| LiDAR 视点网格 | 180 × 12 | 固定 |
| 深度判断容差 $\varepsilon$ | 0.3 m | 固定 |
| 三维前沿簇点数上限 | 10 000 | 固定 |
| `keypose_connect_dist_m` | 被忽略 | 采集位姿不拥有边 |
| `rush_home` | 只能为 false | 返航几何归 FAR |
| 文件式边界 / 禁区 | 必须为空 | 区域几何由任务请求提供 |
| `tsp_use_ortools` | 不支持 | 保留名称 |

## 使用指南

点到点请求直接用插件。`planner.pb.txt` 现在的写法是两行注册，没有写 `tare_planner` 子消息——
`far_planner_id` 的缺省值 `far_planner` 正好对上已配好的 FAR owner：

```text
planner_plugins: "far_planner"
far_planner { … }
# TARE 的点对点请求复用已配置的 FAR owner
planner_plugins: "tare_planner"
```

把 FAR 换成别的 id 时才需要补子消息：`tare_planner { far_planner_id: "<那个 id>" }`（字段号 18）。
旧 id `tare_explorer` 仍能解析，但持续探索不看这些兼容字段。

持续探索走任务入口，启动时用 `--native_rgbd_config` 指定平台 YAML，该 YAML **必须**写
`exploration_options_json`，否则加载器直接报
`native RGB-D configuration must name exploration_options_json`：

```yaml
# --native_rgbd_config 指向的平台 YAML
exploration_options_json: exploration_options.json
```

相对路径以该 YAML 所在目录解析。

JSON 里最先要写全的是三个必填距离与簇大小，缺一个都启动不了：

```json
{
  "gridCellSizeM": 4.0,
  "gridNearbyRadius": 1,
  "viewpointResolutionM": 0.5,
  "viewpointYawSamples": 12,
  "collisionRadiusM": 0.22,
  "minFrontierClusterSize": 5,
  "keyposeSpacingM": 0.5,
  "lookaheadDistanceM": 1.5,
  "atHomeDistM": 0.5,
  "useFrontierPoints": true
}
```

上面这组数只为演示字段关系，不是推荐值：`collisionRadiusM` 必须与实际车体一致，`gridCellSizeM` 与
`gridNearbyRadius` 的乘积才是局部选点半径。字段名支持 ProtoJSON 的 camelCase 与原始 snake_case 两种写法。

验证是否真的在探索，看三件事：

| 观察点 | 健康形态 | 异常含义 |
|---|---|---|
| 选点是否推进 | 每轮有新目标且覆盖增益递减 | 增益长期为 0 说明前沿或表面没建起来 |
| 路线是否可用 | FAR 返回带版本证明的弧 | 大量查询失败说明图与地图版本不一致 |
| 完成判定 | 前沿、重访、区域三者同时收敛 | 只靠覆盖率数字结束会留下未看过的区域 |

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即抛 `shared keypose, lookahead, and home distances must be positive` | 三个必填距离缺一 | 在 JSON 里补齐 |
| 抛 `frontier cluster size must be positive` | `minFrontierClusterSize` 没写 | 补正整数 |
| 抛 `rush_home cannot bypass …` | `rush_home` 设成 true | 关闭；返航由 FAR 几何决定 |
| 抛 `file-based polygon boundaries …` | 用了 PLY / VGH 边界或禁区文件 | 改为运行时任务请求里的多边形 |
| 抛 `invalid shared regional exploration options` | 尺寸、采样数或候选数越界 | 对照参数表的范围逐项核 |
| 老是选同一个方向 | 前方增益虚高，视线证据没生效 | 打开 `use_line_of_sight_lookahead` |
| 三维前沿恒为空 | 体积版本与地图版本不匹配 | 查地图纪元与几何版本 |
| 路线很长但不推进覆盖 | 预测与实测脱节 | 核对观测回执是否真的更新了台账 |
| 走进死角才返航 | `at_home_dist_m` 过大，或返航弧没纳入 | 调小阈值，确认返航检查开启 |

## 小结

TARE 把探索拆成「要求、增益、顺序」三段：滚动体素窗与射线遍历维护地图，前沿用三条并行条件加聚类
筛出边界，视点按球面深度缓冲判可见，增益归一化后按效用选近场小组与远场代表，最后用 FAR 的有向弧
排序并做前瞻。它不拥有路径，也不拥有完成判定——这两件事分别归 FAR 与探索会话，混起来就会在
「为什么不走」和「为什么没结束」上反复误判。

## 延伸阅读

- 路线由谁提供：[FAR：增量可见性图规划器](06_far_planner.md)
- 覆盖作业另一条线：[覆盖作业规划（Fields2Cover）](08_coverage_fields2cover.md)
- 任务侧怎么驱动：[多传感器室内探索任务](../17_Tasks/08_multisensor_exploration.md)
- 选型与对照：[规划综述](09_survey.md)
