# 参数与调试

参数位于 [planner.pb.txt](../../conf/planner.pb.txt) 的 `far_planner { ... }`，字段定义在 [far_planner.proto](../../proto/far_planner.proto)。下表是字段省略时的代码默认值，部署配置可覆盖。长度单位为米，朝向使用弧度。修改配置后重新启动规划进程，以便在可重复的条件下对照。

## 地图、容量与几何

| 参数 | 默认值 | 调试含义 |
|---|---:|---|
| `maximum_nodes` | 4096 | 持久图节点预算。出现 `candidate_limit_reached` 时检查地图范围、轮廓密度和近邻覆盖。增大后要复测边规模、内存及更新峰值 |
| `maximum_cells` | 2000000 | 原生地图读取的累计栅格容量。固定物理范围下，分辨率减半时网格量约增至四倍 |
| `maximum_connections` | 24 | 新节点近邻候选连接数，0 表示尝试完整候选对。拓扑模式采用固定的 16 近邻设置 |
| `horizontal_margin` | 0.05 | 圆足迹外的水平裕度；先依据定位误差和足迹确认合理值 |
| `costmap_footprint_inflated` | false | 只有确认输入阻塞几何已经包含机器人足迹时才置 true。此时边校验把平面额外半径降至近零并清除这层水平裕度 |
| `robot_height` | 0.60 | 机器人本体高度，须为正数 |
| `vertical_margin` | 0.05 | 有高度证据时的垂直裕度 |
| `max_floor_step` | 0.08 | 有高度证据时允许的地面高差 |
| `terrain_corridor_radius` | 0.6 | 局部地形连接走廊半径，0 关闭。二维 Costmap 转换缺少实测高度时该门控不会生效 |

机器人半径来自 Costmap 的圆半径或多边形足迹相对原点的最大顶点距离。二维图仍使用圆形近似。配置含 Costmap 膨胀层时，应核对 [MapHandler](../../planner/far_planner/map_handler.cpp) 将哪些原始代价值转换成占用，再决定 FAR 的预膨胀标记。仅看到 Costmap 有膨胀层不足以判断输入已包含所需足迹。

## 图更新与路线

| 参数 | 默认值 | 调试含义 |
|---|---:|---|
| `dynamic_near_distance` | 12.0 | 近邻尺度与同轮廓连接判定。变大可能引入更多候选和几何检查 |
| `dynamic_wide_distance` | 20.0 | 宽邻域尺度，用于动态集合统计，须不小于近邻距离 |
| `edge_confirmation_votes` | 1 | 合法范围 1–32；连续确认逻辑用于未挂接 `DynamicGraph` 的分支。当前原生插件安装动态策略，不能用此字段设定固定的入边确认帧数 |
| `edge_deletion_votes` | 1 | 合法范围 1–32；原生插件用于构造动态选项，窗口长度为 `max(10, edge_deletion_votes)`。当前边准入按窗口票数进行，未单独按该字段实现连续拒绝帧数 |
| `goal_adjust_radius` | 2.0 | 受阻目标可调整的最大距离，0 关闭。精确 GetPlan 的返回规则见 [使用手册](usage.md) |
| `momentum_distance` | 0.5 | 同一目标下近期路线复用的移动尺度，复用前仍检查剩余段 |
| `momentum_threshold` | 5 | 连续复用次数上限，0 强制关闭复用，便于做回归基线 |
| `topology_filter` | false | 实验拓扑及边界模式，包含不同的候选连接、未知空间与回退行为。请独立保存对照结果 |
| `use_image_contours` | false | 在带机器人位姿的更新中启用图像轮廓。点云占用可叠加在两种轮廓模式的输入地图上 |

调投票时直接观测边的失效与恢复。稳定边身份的复核保留投票窗口，同一观测快照的重复请求不推进票数。当前几何可直接否决连接，实测走廊只提供标记。默认节点连接的最大弦长为 30 m，这是 [源码常量](../../planner/far_planner/far_planner_constants.hpp)，没有对应的 FAR pbtxt 字段。

## 点云输入

| 参数 | 默认值 | 调试含义 |
|---|---:|---|
| `terrain_cloud_channel` | 空 | 当前环境或周边地形点云通道 |
| `scan_cloud_channel` | 空 | 当前扫描通道，启用扫描体素膨胀及射线标记。留空时普通地形点只按障碍处理 |
| `rgbd_cloud_channel` | 空 | RGB-D 点云通道 |
| `sensor_range` | 20.0 | 点云接收与提取范围。放大前先检查局部体素及图像尺寸开销 |
| `ceil_height` | 2.0 | 扫描体素堆栈的垂直半跨度 |

[ScanHandler](../../planner/far_planner/scan_handler.cpp) 要求原生 PointCloud2 带采集时间和 frame。与规划地图不同的 frame 使用 Autonomy TF 在采集时间变换 XYZ，缺少对应变换时丢弃该帧。按通道拒绝重复及乱序时间戳；在线点云缓存按接收时间在下一次更新时过期（当前为 1 秒），世代切换清除缓存。请接入已分类的障碍点云。直接叠加含地面的原始扫描会把地面点投影成占用。已知地面、玻璃或遮挡仍需要来源明确的地图和执行观测。默认栅格模式按新增和清除单元的包围盒复核。图像轮廓模式或实验拓扑投影规则切换时使用全域复核，相关耗时应单独记录。

## 排查顺序

| 现象 | 先查什么 | 复验 |
|---|---|---|
| 起点或终点被拒绝 | frame、地图范围、四元数、未知格、足迹半径及预膨胀标记。搜索日志 `FAR_ROUTE_START_UNSAFE`、`FAR_ROUTE_GOAL_UNSAFE` | 在明确空旷区域用零容差发一笔已知可达请求，再复现问题位置 |
| 障碍已变化但图未响应 | `map_epoch`、`geometry_revision`、脏区；点云是否因 TF、时间戳或缓存过期被拒绝，以及规划更新是否已消费点云 | 固定起终点复现门开启、遮挡、恢复，记录失效、重连和复核数 |
| 栅格能绕行但图经常断开 | 图限额、近邻候选、轮廓和门洞是否保留。观察 `used_grid_fallback` | 固定地图逐项对比 `maximum_nodes`、`maximum_connections` 和轮廓模式 |
| 查到路线但底盘拒绝 | 执行层的实测障碍、净空、地面与动力学约束 | 对照同一地图 frame 里的路线、局部观测和执行拒绝原因 |
| 规划延迟尖峰 | 分开统计地图读取、图更新、端点几何检查、搜索及栅格回退。检查 `full_refresh` 和 `revalidated_edges` | 固定输入采集 P50/P95/P99，同时记录节点、边、地图大小及回退率 |
| 探索误判完成 | 检查观测前缀是否真的覆盖目标要求，以及图候选是否达到上限 | 查上层覆盖证明与独立连通性复核 |

计时以目标硬件的记录为准。论文的更新频率和延迟来自其部署与实验，本仓库由实际请求和地图更新驱动。 [上游论文](https://frc.ri.cmu.edu/~zhangji/publications/IROS_2022.pdf)
