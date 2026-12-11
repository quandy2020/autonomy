# 导航与规划消息

这一组承载「怎么走」：目标、路径、里程计、动作与错误码。规划产出路径，控制消费路径，任务下发目标。
本页按「一次导航穿过哪些消息」组织，并给出 13 个动作的真实清单。

![目标、路径、控制与结果，及 13 个动作的分类](images/fig_nav_msg_chain.png)

上半段是一次导航的消息链，下半段是 `nav_actions.proto` 里 13 个动作按用途的四分。最容易误解的
是 `Result`——它只有错误码，没有「走到第几个点」这类进度。

## 分组归属

早前文档写的 `planning_msgs` 与 `error_code` 两个分组并不存在。实际分散在五处：

| 位置 | 文件数 | 内容 |
|---|---|---|
| `nav_msgs` | 10 | `path`、`odometry`、`costmap`、`route`、`speed_limit`、`voxel_grid` 等 |
| `trajectory_msgs` | 4 | 轨迹点与关节轨迹 |
| `control_msgs` | 27 | 控制器状态与接口 |
| `status_msgs` | 1 | 全栈统一的 `StatusCode` |
| `actions/nav_actions.proto` | 1 文件 13 动作 | 导航与运动原语 |

`status_msgs` 只有一个文件，却是所有动作 `Result` 的公共依赖。

## 三段消息

每个动作（action）都是三段：

| 段 | 内容 | 谁写 |
|---|---|---|
| Goal | 目标与插件标识 | 调用方 |
| Feedback | 进度与恢复次数 | 服务端持续推 |
| Result | `error_code` + `error_msg` | 服务端在结束时写 |

以 `NavigateToPoseAction` 为例：Goal 是 `pose` + `behavior_tree`；Feedback 有 `current_pose`、
`navigation_time`、`estimated_time_remaining`、`number_of_recoveries`、`distance_remaining`；
Result 只有 `error_code` 与 `error_msg`。

多点版本 `NavigateThroughPosesAction` 的 Feedback 多一个 `number_of_poses_remaining`——
**剩余段数只在 Feedback 里**，Result 里没有。想记录「走到第几个点」必须订阅 Feedback。

## 动作清单

`nav_actions.proto` 一共定义 13 个动作，按用途分四类：

| 类别 | 动作 |
|---|---|
| 规划与控制 | `ComputePathToPose`、`ComputePathThroughPoses`、`SmoothPath`、`FollowPath`、`FollowWaypoints` |
| 导航入口 | `NavigateToPose`、`NavigateThroughPoses` |
| 运动原语 | `Spin`、`BackUp`、`DriveOnHeading`、`Wait` |
| 其它 | `AssistedTeleop`、`DummyBehavior` |

两类入口的区别值得说清：`NavigateToPose` 走整棵行为树（含恢复），`FollowPath` 只跟着一条已有路径
跑，没有规划与恢复。调算法时用后者更可控，出货用前者。

## Id 字段是给工厂的

`FollowPathAction.Goal` 有四个 id：

| 字段 | 作用 | 留空时 |
|---|---|---|
| `path` | 要跟踪的路径 | 直接失败 |
| `controller_id` | 选控制器插件 | 用默认控制器 |
| `goal_checker_id` | 选到达判定 | 用默认检查器 |
| `progress_checker_id` | 选进度判定 | 用默认检查器 |

后三个就是「同一次运行里换实现做对比实验」的入口。注意它们只是字符串，选不到插件时的行为由工厂
决定——不会在这里做校验。

## 路径与里程计

| 消息 | 关键字段 | 陷阱 |
|---|---|---|
| `Path` | `header` + `repeated PoseStamped` | 空数组是合法值，不代表有效路径 |
| `Odometry` | `header`、`child_frame_id`、`pose`、`twist` | `child_frame_id` 声明「这个位姿属于哪个坐标系」 |
| `Costmap` | 元数据 + 代价数据 | 与占据栅格语义不同：一个测世界，一个算成本 |

`child_frame_id` 缺失会让变换链断裂：下游只知道「有个位姿」，不知道它相对谁。

## 服务

| 服务 | 输入 | 输出 |
|---|---|---|
| 路径有效性 | 路径 + 最大代价 | 是否仍可通行 |

同步问答，适合「快速判断」。不要用它做长计算——它会阻塞调用方线程。

## 错误码

`StatusCode` 的分布见[任务接口参考](../17_Tasks/07_api_reference.md)：

| 段 | 用途 | 例子 |
|---|---|---|
| 0 | 成功 | `OK` |
| 2–9 | 通用 | `INVALID_ARGUMENT`、`DEADLINE_EXCEEDED` |
| 100–105 | 导航 | `NAVIGATION_NO_PATH`(104)、`NAVIGATION_BUSY`(105) |
| 6000+ | 内部细码 | 只进 `StatusPb`，不进动作 `Result` |

动作 `Result` 里只放细码（0–2099 这一段），内部诊断用的 6000+ 不会出现在这里。

## 失效条件

| 条件 | 现象 |
|---|---|
| 从 `Result` 里找剩余段数 | 永远拿不到，它在 Feedback |
| 把空 `Path` 当有效 | 下游跟着一条零点的路径，原地不动 |
| 忽略 `child_frame_id` | 位姿与地图错位 |
| 用 `FollowPath` 期待自动恢复 | 没有恢复逻辑，失败即失败 |
| 把 `Costmap` 当占据栅格 | 通行判断依据错，可能穿墙 |

## 小结

导航消息分散在 `nav_msgs`、`trajectory_msgs`、`control_msgs`、`status_msgs` 与 `nav_actions.proto`；
规划分组与错误码分组不存在。每个动作三段：Goal 带 id、Feedback 带进度、Result 只带错误码。
13 个动作分四类，两条导航入口的差别在于是否走行为树。

## 延伸阅读

- 传感器与地图消息：[传感器与地图消息](07_sensor_map_msgs.md)
- 动作的调用形态： [服务概述](../15_Bridge/rpcs/02_service_overview.md)
- 状态码全表：[任务接口参考](../17_Tasks/07_api_reference.md)
- 全量字段表：[动作](fields/actions.md)、[服务](fields/srvs.md)

接下来读：[消息体系综述](09_survey.md)。
