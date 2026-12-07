# 配置参数

## 配置入口

| 配置源 | 生效位置 |
|---|---|
| PlannerServer TextFormat | [planner.pb.txt](../../conf/planner.pb.txt) 注册 tare_planner 和 FAR。可用 tare_planner 子消息指定 far_planner_id，FAR 参数仍在 far_planner 块。 |
| 任务平台 YAML | autonomy.task 的 --native_rgbd_config。配置输入通道、CameraInfo/静态 TF、坐标系、Atlas 状态、地图范围与分辨率、机器人轮廓、任务预算及输出路径。 |
| 共享探索 JSON | YAML 的 exploration_options_json 指向该文件，相对路径以 YAML 所在目录解析。支持 ProtoJSON 的 camelCase 或原始 snake_case 名称。 |
| 运行时任务请求 | 目标、探索允许区域、禁区和任务操作。区域约束使用 automsgs 多边形。 |

点到点调用的 planner_id 可选 tare_planner。RGB-D 探索会话的 route_service、planner_id 和 controller_id 用于路线查询和执行，应对应实际部署的所有者。旧插件 ID tare_explorer 仍可解析，TextFormat 子消息字段使用 tare_planner，字段号为 18。[规划配置 schema](../../proto/planning_options.proto)、[探索配置 schema](../../../task/exploration/proto/exploration_options.proto)、[任务选项映射](../../../task/exploration/integration/native_session_factory.cpp)

far_planner_id 默认为 far_planner，引用的插件必须以 FarPlanner 类型注册。TarePlannerOptions 中已标记 deprecated 的兼容字段不参与持续探索。持续探索的前沿阈值应写入 ExplorationOptions。[TARE 插件 schema](../../proto/tare_planner.proto)

## 探索算法参数

| 字段 | 含义及有效范围 |
|---|---|
| grid_cell_size_m | 全局区域边长，单位 m，要求大于 0。值增大后区域数量通常减少。 |
| grid_nearby_radius | 正整数。局部选点半径是该值乘 grid_cell_size_m。 |
| viewpoint_resolution_m | 粗采样 XY 间距，单位 m，要求大于 0。启用三维视点场时也用于换算 XY 物理范围。 |
| viewpoint_yaw_samples | 每个位置的航向采样数，1–360。增加该值会扩大预测工作量。 |
| collision_radius_m | 机器人平面足迹半径，单位 m，要求大于 0。RGB-D 装配时需与 YAML robot_radius 一致。 |
| use_frontier_points | 控制前沿是否进入权威覆盖要求及公平调度，应显式写出期望布尔值。 |
| min_frontier_cluster_size | 接纳前沿的最少点数，要求正整数。三维路径另有 10,000 点簇上限。 |
| frontier_cluster_tolerance_m | 前沿样本连边的最大物理距离，大于 0。未提供时为 1.0 m。 |
| minimum_incremental_surface_gain / minimum_incremental_frontier_gain | 可选局部接纳阈值，范围 [0, 1]。未设置时采用原生策略默认 0.01。含义是加权归一化的边际增益。 |
| local_diversification_ratio / local_diversification_seed | 近优候选池比例与 uint64 种子。比例范围 (0, 1]，原生默认 0.9；种子原生默认 0。 |
| local_path_optimization_iters | 本地选集尝试数，允许 0–64，实现至少尝试一次。加大后应关注候选评估及路径查询开销。 |
| tsp_exact_max_nodes | 精确有向访问排序的最大候选数，1–18。更大集合用贪心。当前访问候选上限为 128。 |
| tsp_use_two_opt | 对较大可行序列进行有向反转改进，改进仍依赖有效有向路段。 |
| keypose_spacing_m | 实测采集位姿账本的最小 XY 保留间距，单位 m，严格为正。 |
| lookahead_distance_m / at_home_dist_m | 路径前瞻弧长和实测返航位置阈值，单位 m，均要求大于 0。 |
| use_momentum / momentum_dist_m | 启用实测位移对远程迁移排序的偏好及最小采样位移。启用时距离要求大于 0，单位 m。 |
| momentum_thred / far_path_momentum_thred | 激活与释放偏好的计数阈值，非负。对应计数超过阈值时切换状态。 |

采样分页、超时、公平间隔和证据门限以原生 Options 类型和集成装配为准。Proto3 普通数值和布尔字段省略时分别得到 0 和 false。共享 JSON 中被强校验的正值需要显式提供。[策略默认值](../../planner/tare_planner/strategy/hierarchical_coverage_options.hpp)、[会话参数](../../../task/exploration/exploration_context.hpp)

## 几何、传感器与证据

| 字段 | 含义及约束 |
|---|---|
| map_frame | 可选一致性声明。填写时需与平台 navigation_frame 一致。 |
| depth_min_m / depth_max_m / depth_stride | 非零时需与 YAML 标定深度范围和采样步长一致。 |
| camera_height_m / ground_height_tol_m / costmap_resolution_m | 非零时分别与实际外参高度、地图地板跨度容差及实测分辨率一致。 |
| sensor_range_m | 限制 RGB-D 输入和预测远端深度。有效值在标定深度范围内，0 表示使用平台范围。 |
| use_line_of_sight_lookahead | 决定是否用同版本视线证据限制前瞻。 |
| use_terrain_height | 启用基于实测地板和三维体积的执行净空约束，依赖完整的 RGB-D 几何及机器人尺寸。 |
| viewpoint_num_x / viewpoint_num_y / viewpoint_num_z / viewpoint_resolution_z_m | 当上述任一功能开启时，要求正值。分配体素数按轴为 ceil(视点轴数 × 轴分辨率 / 实测占用分辨率)，乘积受 mapping_maximum_voxels 约束。 |
| YAML observation_valid_for | 观测有效期，范围 (0, 5] 秒，加载器默认 0.75。 |
| YAML mapping_resolution / mapping_maximum_voxels | 实测地图体素边长和分配上限。改变分辨率或范围时，需观察体素数、更新耗时和内存。 |

通用 LiDAR 视点预测的角度网格固定为 180 × 12，容差固定为 0.3 m，角度膨胀使用两倍实测体素边长。当前 RGB-D YAML 加载器固定安装 RGB-D 输入。LiDAR 可通过通用原生装配连接带实测标定的 LiDAR 源。[RGB-D 配置加载器](../../../task/exploration/integration/native_rgbd_platform.cpp)、[LiDAR 实现](../../planner/tare_planner/observation/lidar_visibility_model.cpp)

## 保留字段与上游配置差异

- keypose_connect_dist_m 由原生位姿账本忽略。路径连接属于 FAR。
- rush_home、文件式边界和禁区的非默认设置会被拒绝。返航通过 FAR，区域约束由任务请求提供。
- 当前 RGB-D 加载器会拒绝非默认的先验地图、任务侧 costmap、LiDAR 主输入、旧点云参数、旧任务完成比例及 FAR 行为字段。FAR 图参数在 PlannerServer 的 far_planner 配置中维护。
- tsp_use_ortools 已作为保留名称，当前共享 JSON 不支持该键。相关差异见[路线图](roadmap.md)。
