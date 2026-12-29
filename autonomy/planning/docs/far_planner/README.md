# FAR Planner

基于 CMU FAR 动态可见图的原生全局规划器。算法核沿用原版模块划分，运行时不依赖 ROS。输入输出使用 Autolink、`automsgs`、Costmap 与 `MapReadView`。

| 项目 | 位置 |
| --- | --- |
| 源码 | [`autonomy/planning/planner/far_planner/`](../../planner/far_planner/) |
| 配置 | [`autonomy/planning/proto/far_planner.proto`](../../proto/far_planner.proto) |
| 使用手册 | [FAR：动态可见性图规划器](../../../../docs/source/03_autonomy/planning/06_far_planner.md) |

## 阅读顺序

| 顺序 | 文档 | 内容 |
| --- | --- | --- |
| 1 | [命名与目录](guide/naming.md) | 目录分层、文件清单、命名规则、通道默认名 |
| 2 | [架构](guide/architecture.md) | 层次职责、模块边界、运行时隔离 |
| 3 | [算法流程](guide/algorithm.md) | 地形建模、轮廓、可见图、路径搜索与编码 |
| 4 | [数据流](guide/dataflow.md) | 地图读取、感知接入、图更新、路径搜索、提交 |
| 5 | [接口](api/interfaces.md) | 插件 API、会话 API、proto 字段 |
| 6 | [使用](guide/usage.md) | 部署检查、构建、失败模式 |
| 7 | [对齐](alignment.md) | 与原版 FAR 的模块对照与 native 约束 |

按角色阅读：改目录或命名先看命名页；改算法步骤先看算法流程；改调度或会话先看架构与数据流；改对外契约先看接口页。

## 职责划分

| 类型 | 职责 |
| --- | --- |
| `FarPlanner` | 插件契约、地图读取、配置版本、路径提交 |
| `FarRoutePlanner` | 持有一份 FAR 会话；感知接入、图更新、路径搜索、路径编码 |
| `Scheduler` | 编排 `MapHandler` / `ScanHandler` → `ContourDetector` / `ContourGraph` → `DynamicGraph` → `GraphPlanner` |

探索任务与普通导航共用同一份 `FarRoutePlanner`，不创建第二份图。

## 实现边界

- 原版 FAR 发布下一航点；native `CreatePlan` 返回完整折线，供 PlannerServer 使用。
- 默认接入 `/terrain_cloud`、`/odom`；未收到地形云时回退 occupancy。
- 图搜索由规划请求触发；地图就绪后，点云与 odom 回调会立即刷新可见图。
- 全局路线成功不认证三维执行；`FarRoute::execution_verified` 保持 `false`。
