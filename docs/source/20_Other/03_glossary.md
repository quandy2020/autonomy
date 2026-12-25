# 术语表

术语表统一「同一个东西怎么叫」，并给出会被反复引用的数字的唯一口径。术语先对齐，数字再对齐，
后面各页就不会各说一套。

![文档里会反复被引用的九个数字](images/fig_doc_numbers.png)

这九个数字每个都标了口径。改动代码后它们可能变，**变了要先改这一页**，其余页面跟着改——
不然读者会在两页里读到两个不同的「RPC 总数」。

## 数字与口径

| 数字 | 指什么 | 怎么数的 |
|---|---|---|
| 15 | `autonomy` 下的目录 | 14 个有 `CMakeLists.txt`（可编）+ `tools`（Python，不编） |
| 24 | 消息分组 | `automsgs/proto/msgs/` 下的子目录数 |
| 13 | action | `automsgs/proto/actions/nav_actions.proto` 里的 `message *Action` |
| 74 | RPC | `automsgs/proto/rpcs/*.proto` 里的 `rpc` 行，逐条统计 |
| 10 | 服务 | `rpcs/` 下有 `service` 定义的 `.proto` 文件数（`common.proto` 不算） |
| 8 | 可编包 | `autonomy` 本身 + 7 个卫星包（6 个 CMake + `autosim` 为 Python） |
| 5 | 仿真后端 | `BACKENDS`：`habitat` / `fake` / `isaac` / `mujoco` / `gzsim` |
| 7 | 机器人 profile | `robot/profiles.py` 里的 `PROFILES`；2 个带 USD、5 个仅 URDF |
| 3 | 构建预设 | `CMakePresets.json` 的 configurePresets |

:::{note}
**不要引用「文档共 N 页」「配图共 N 张」这类数字。** 它们每轮维护都在变，写进正文只会制造
过期内容。本页刻意不列。
:::

## 系统与包

| 术语 | 英文 | 含义 |
|---|---|---|
| 整机栈 | stack | 从驱动到任务的一整套软件 |
| 域 | domain | `autonomy/` 下按职责切分的子目录，可独立编译 |
| 可编包 | buildable package | 有自己的构建文件、能单独出产物的目录 |
| 卫星包 | sibling package | 与 `autonomy/` 平级的配套包（`automsgs`、`autolink` 等），不是外部依赖 |
| 域开关 | `AUTONOMY_BUILD_<MOD>` | 每个域一个 option，**缺省 ON** |

## 通信

| 术语 | 英文 | 含义 |
|---|---|---|
| 通道 | channel | 按名字绑定的数据流；`message_type` 只是声明 |
| 通道 id | `channel_id` | 名字规范化后注册得到的整数，绑定实际用它 |
| 写者与读者 | writer / reader | 通道两端 |
| 服务 | service | 同步一问一答 |
| 动作 | action | 有目标、反馈、结果的长任务 |
| 遥操 | teleop | 遥控操作；正文统一写「遥操」，不写「遥操作」 |
| 细码 | thin code | 出现在 RPC `Status.code` 里的码（0–2099 段） |
| 细粒度码 | fine code | 只写内部 `StatusPb` 的码（1000+/6000+/7000+） |

## 导航与控制

| 术语 | 英文 | 含义 |
|---|---|---|
| 代价地图 | costmap | 分层代价栅格，值是「通行成本」 |
| 占据栅格 | occupancy grid | 测出来的世界，值 `-1 / 0–100` |
| 栅格地图 | grid map | 多层浮点网格 |
| 行为树 | behavior tree | 表达顺序与条件的执行结构 |
| 导航器 | navigator | 组织 BT 与插件、对外提供 action 的模块 |
| 独占槽 | exclusive slot | 导航类任务共用的准入位置，槽满时按 `allow_preemption` 处理 |
| 软失败 | soft failure | 已有路径时重规划失败仍返回 SUCCESS |

## 感知与定位

| 术语 | 英文 | 含义 |
|---|---|---|
| 位姿 | pose | 位置加朝向 |
| 变换 | transform | 两坐标系之间的位姿关系 |
| 重定位 | relocalization | 在地图中重新确定位姿 |
| 回环 | loop closure | 用重复观测修正累积误差 |
| letterbox | letterbox | 保持长宽比缩放后居中填充到网络输入尺寸 |
| 感受野 | receptive field | 一个输出点能看到的输入范围 |

## 算法与模型代号

仓库里大量模块用代号命名。下表按「这个代号是干什么的」排列，避免在不同页面读到不同称呼。

| 代号 | 属于 | 一句话说清 | 详见 |
|---|---|---|---|
| Atlas | 定位 | ORB-SLAM3 的移植，单目、双目、RGB-D 及各自的惯性模式 | [Atlas](../06_Localization/08_atlas/guide.md) |
| Argus | 定位 | Voxel-SLAM 激光惯性后端，吃 `/imu` 与 `/points`，图像不参与 | [Argus](../06_Localization/06_argus.md) |
| Cartographer | 定位 | 2D/3D 激光建图与纯定位，前端概率栅格加后端位姿图 | [Cartographer](../06_Localization/07_cartographer/guide.md) |
| FAR | 规划 | 增量可见性图，给探索提供有向路线与图版本证据 | [FAR](../08_Planning/06_far_planner.md) |
| TARE | 规划 | 探索选点：前沿与表面要求、两层选点、有向排序 | [TARE](../08_Planning/07_tare_exploration.md) |
| Fields2Cover | 规划 | 覆盖作业：地头内缩、条带生成、访问排序、转弯连接 | [覆盖作业规划](../08_Planning/08_coverage_fields2cover.md) |
| CenterPoint | 感知 | 激光三维检测：点云转伪图，六个头出旋转框 | [激光 3D 检测](../10_Perception/16_lidar_centerpoint.md) |
| LingBot-Depth | 感知 | RGB 加稀疏深度到稠密米制深度，定位是「细化」 | [深度细化](../10_Perception/09_depth_estimation.md) |
| UAST | 感知 | 深度加里程计直接出控制量，15 格 primitive 加五次多项式 | [目标跟踪](../10_Perception/17_tracking.md) |
| MiniCPM-RobotTrack | 感知 | RGB 加文本出 8 个 waypoint 再转速度 | [目标跟踪](../10_Perception/17_tracking.md) |
| DeFM | 感知 | 冻结的深度基础模型，输出 patch token 与全局特征 | [冻结 DeFM 深度特征](../10_Perception/14_defm_depth_features.md) |
| SanD | 控制 | 扩散式规划加样条执行准入，PolicyController 的一条分支 | [SanD 执行安全](../09_Control/controller/08_sand_execution_safety.md) |

代号只是入口，判断「能不能用」要看各页末尾的边界那一节：例如 UAST 与 MiniCPM 的产物是控制量而不是
目标身份，Fields2Cover 缺省不参与编译，SanD 的准入不等于实机验收。

## 仿真

| 术语 | 英文 | 含义 |
|---|---|---|
| 后端 | backend | `habitat` / `fake` / `isaac` 三选一 |
| profile | robot profile | 一个机器人的 URDF、USD、轮距、基座高度与传感器帧名 |
| `root_height` | — | URDF 静止姿态最低点离地高度，用来把机器人放到地面上 |
| 能力位 | capability | `surround`、`panorama` 等五个开关，后端声明、调用方不按名字分支 |

## 常见缩写

| 缩写 | 全称 | 含义 |
|---|---|---|
| TF | transform | 坐标变换树 |
| IMU | inertial measurement unit | 惯性测量单元 |
| ESDF | euclidean signed distance field | 欧氏符号距离场 |
| MPPI | model predictive path integral | 采样型模型预测控制 |
| TARE | — | 探索后端之一（`rgbd_tare`） |
| LIO | lidar-inertial odometry | 激光惯性里程计（Argus） |
| BT | behavior tree | 行为树 |
| NMS | non-maximum suppression | 非极大值抑制 |
| OBB | oriented bounding box | 有向框（带旋转角的矩形框） |
| SOC | state of charge | 电池剩余电量，回充判决用百分比 |
| EP | execution provider | ONNX Runtime 的执行后端，`cpu` 或 `cuda` |

## 使用指南

写作时首次出现用「中文（English，缩写）」，之后只用缩写；同一文档内不重复解释。

## 易混词对照

| 易混 | 区别 |
|---|---|
| 通道与话题 | 两者都按名字匹配；通道多一层 id 与进程内投递 |
| 代价地图与占据栅格 | 前者是规划算出的成本，后者是测出来的世界 |
| 位姿与变换 | 前者描述物体，后者描述两个坐标系 |
| 卫星包与外部依赖 | 前者在同一 checkout 里，后者要另行获取 |
| 软失败与硬失败 | 前者有路径就继续，后者交给恢复子树 |
| 细码与细粒度码 | 前者对外，后者只进内部诊断 |
| action 定义与 BT 动作节点 | 前者是 proto 消息（13 个），后者是实现类（13 个），集合不同 |
| 跟踪与跟随 | 前者维持跨帧身份，后者是「跟过去」的动作；UAST 与 MiniCPM 的产物是控制量 |
| 两套 KalmanFilter | `common/kalman_filter` 是 Eigen 矩阵版（平面 EKF 在用）；`common/state_estimation` 是 CRTP 模板版（只有单测） |
| 参数导数与物理时间导数 | 前者对归一化参数 u 求导，后者对秒求导；`StartControlPoints` 要求的是前者 |
| 深度细化与深度估计 | 前者必须给原始深度，只补缺失；后者只给 RGB |
| 覆盖与探索 | 前者在已知多边形里铺满，后者先发现有什么 |
| 零速写入与停稳回执 | 写零速只是传输结果，物理停稳需要底盘授权 |
| 门控与闸门 | 前者守安全（限速、去重前的急停、看门狗），后者守准入（急停锁存、`cmd_id` 去重、独占槽） |

## 两处都叫「13 个动作」

| 指什么 | 位置 | 数量 |
|---|---|---|
| action 定义 | `automsgs/proto/actions/nav_actions.proto` 的 `message *Action` | 13 |
| 行为树动作节点类 | `autonomy/task/navigation/plugins/action/*.cpp` | 13 个文件，注册 18 个名字 |

数量相同纯属巧合，两个集合没有一一对应关系：一个 proto 可以没有对应节点（如
`DummyBehavior`），一个节点也可能只对内部服务（如 `ClearCostmap`）。引用时写清是哪一种。

## 小结

术语先对齐数量级，再对齐定义：15 域、24 消息组、13 action、74 RPC、10 服务、8 可编包、
3 后端、5 profile、3 预设。易混的六组词各有明确区别，写文档时按这张表统一。

## 延伸阅读

- 仓库结构： [仓库结构与包](../01_Instructions/04_repository.md)
- 消息分组：[核心消息类型](../14_Commsgs/06_core_msgs.md)
- 仿真后端：[仿真概览](../12_Simulation/01_overview.md)

接下来读：[版本记录](04_changelog.md)。
