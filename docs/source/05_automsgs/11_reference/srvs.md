# 服务（srvs）

覆盖 18 个 proto 文件：字段号、类型、标签、源码行号与注释均取自定义文件。本页由 `docs/tools/gen_automsgs_fields.py` 生成，改 `.proto` 后重跑，不要手改。

列的含义见[字段参考](index.md)的「读表方法」一节；本页只给数据。

## `srvs/add_diagnostics.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-adddiagnostics)=
### AddDiagnostics

完整名 `automsgs.srvs.AddDiagnostics`；定义于 `srvs/add_diagnostics.proto:20`。

Service to add analyzers to the diagnostic aggregator at runtime.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-adddiagnostics-request)=
### Request

完整名 `automsgs.srvs.AddDiagnostics.Request`；定义于 `srvs/add_diagnostics.proto:22`。

Request message.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `load_namespace` | `string` | — | Namespace under which analyzer parameters have been loaded (global name). |

(msg-automsgs-srvs-adddiagnostics-response)=
### Response

完整名 `automsgs.srvs.AddDiagnostics.Response`；定义于 `srvs/add_diagnostics.proto:28`。

Response message.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `success` | `bool` | — | True if new diagnostics were added successfully. |
| 2 | `message` | `string` | — | Additional information about success or failure. |

## `srvs/clear_costmap_around_robot.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-clearcostmaparoundrobot)=
### ClearCostmapAroundRobot

完整名 `automsgs.srvs.ClearCostmapAroundRobot`；定义于 `srvs/clear_costmap_around_robot.proto:20`。

Formerly nav2_msgs/srv/; now automsgs.srvs.ClearCostmapAroundRobot

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-clearcostmaparoundrobot-request)=
### Request

完整名 `automsgs.srvs.ClearCostmapAroundRobot.Request`；定义于 `srvs/clear_costmap_around_robot.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `reset_distance` | `float` | — | 以机器人为中心清除的半径，米 † |

(msg-automsgs-srvs-clearcostmaparoundrobot-response)=
### Response

完整名 `automsgs.srvs.ClearCostmapAroundRobot.Response`；定义于 `srvs/clear_costmap_around_robot.proto:25`。

该消息没有字段。

## `srvs/clear_costmap_except_region.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-clearcostmapexceptregion)=
### ClearCostmapExceptRegion

完整名 `automsgs.srvs.ClearCostmapExceptRegion`；定义于 `srvs/clear_costmap_except_region.proto:20`。

Formerly nav2_msgs/srv/; now automsgs.srvs.ClearCostmapExceptRegion

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-clearcostmapexceptregion-request)=
### Request

完整名 `automsgs.srvs.ClearCostmapExceptRegion.Request`；定义于 `srvs/clear_costmap_except_region.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `reset_distance` | `float` | — | 保留区域之外清除的半径，米 † |

(msg-automsgs-srvs-clearcostmapexceptregion-response)=
### Response

完整名 `automsgs.srvs.ClearCostmapExceptRegion.Response`；定义于 `srvs/clear_costmap_except_region.proto:25`。

该消息没有字段。

## `srvs/clear_entire_costmap.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-clearentirecostmap)=
### ClearEntireCostmap

完整名 `automsgs.srvs.ClearEntireCostmap`；定义于 `srvs/clear_entire_costmap.proto:20`。

Clear the entire costmap.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-clearentirecostmap-request)=
### Request

完整名 `automsgs.srvs.ClearEntireCostmap.Request`；定义于 `srvs/clear_entire_costmap.proto:21`。

该消息没有字段。

(msg-automsgs-srvs-clearentirecostmap-response)=
### Response

完整名 `automsgs.srvs.ClearEntireCostmap.Response`；定义于 `srvs/clear_entire_costmap.proto:23`。

该消息没有字段。

## `srvs/compute_agent.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-computeagent)=
### ComputeAgent

完整名 `automsgs.srvs.ComputeAgent`；定义于 `srvs/compute_agent.proto:23`。

Update a single pedestrian by id (HuNav ``/compute_agent``).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-computeagent-request)=
### Request

完整名 `automsgs.srvs.ComputeAgent.Request`；定义于 `srvs/compute_agent.proto:24`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_agents` | {ref}`automsgs.msgs.hunav_msgs.Agents <msg-automsgs-msgs-hunav-msgs-agents>` | — | 当前所有智能体 † |
| 2 | `robot` | {ref}`automsgs.msgs.hunav_msgs.Agent <msg-automsgs-msgs-hunav-msgs-agent>` | — | 机器人本体 † |
| 3 | `agent_id` | `int32` | — | 要计算的智能体编号 † |
| 4 | `dt` | `double` | — | 时间步，秒 † |

(msg-automsgs-srvs-computeagent-response)=
### Response

完整名 `automsgs.srvs.ComputeAgent.Response`；定义于 `srvs/compute_agent.proto:31`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `updated_agent` | {ref}`automsgs.msgs.hunav_msgs.Agent <msg-automsgs-msgs-hunav-msgs-agent>` | — | 更新后的智能体 † |
| 2 | `success` | `bool` | — | 是否成功 † |
| 3 | `message` | `string` | — | 说明 † |

## `srvs/compute_agents.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-computeagents)=
### ComputeAgents

完整名 `automsgs.srvs.ComputeAgents`；定义于 `srvs/compute_agents.proto:25`。

HuNavSim-compatible step: advance every pedestrian given robot state. Autolink channel default: ``/compute_agents``. Mirrors hunav_msgs/srv/ComputeAgents.srv.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-computeagents-request)=
### Request

完整名 `automsgs.srvs.ComputeAgents.Request`；定义于 `srvs/compute_agents.proto:26`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_agents` | {ref}`automsgs.msgs.hunav_msgs.Agents <msg-automsgs-msgs-hunav-msgs-agents>` | — | 当前所有智能体 † |
| 2 | `robot` | {ref}`automsgs.msgs.hunav_msgs.Agent <msg-automsgs-msgs-hunav-msgs-agent>` | — | 机器人本体 † |
| 3 | `dt` | `double` | — | Integration step (s). 0 → server default (e.g. 1/control_hz). |

(msg-automsgs-srvs-computeagents-response)=
### Response

完整名 `automsgs.srvs.ComputeAgents.Response`；定义于 `srvs/compute_agents.proto:33`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `updated_agents` | {ref}`automsgs.msgs.hunav_msgs.Agents <msg-automsgs-msgs-hunav-msgs-agents>` | — | 更新后的智能体集合 † |
| 2 | `success` | `bool` | — | 是否成功 † |
| 3 | `message` | `string` | — | 说明 † |

## `srvs/empty.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-empty)=
### Empty

完整名 `automsgs.srvs.Empty`；定义于 `srvs/empty.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-empty-request)=
### Request

完整名 `automsgs.srvs.Empty.Request`；定义于 `srvs/empty.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `empty` | {ref}`automsgs.msgs.std_msgs.Empty <msg-automsgs-msgs-std-msgs-empty>` | — | 空消息，没有字段 † |

(msg-automsgs-srvs-empty-response)=
### Response

完整名 `automsgs.srvs.Empty.Response`；定义于 `srvs/empty.proto:28`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `empty` | {ref}`automsgs.msgs.std_msgs.Empty <msg-automsgs-msgs-std-msgs-empty>` | — | 空消息，没有字段 † |

## `srvs/get_costmap.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-getcostmap)=
### GetCostmap

完整名 `automsgs.srvs.GetCostmap`；定义于 `srvs/get_costmap.proto:22`。

Formerly nav2_msgs/srv/; now automsgs.srvs.GetCostmap

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-getcostmap-request)=
### Request

完整名 `automsgs.srvs.GetCostmap.Request`；定义于 `srvs/get_costmap.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `specs` | {ref}`automsgs.msgs.nav_msgs.CostmapMetaData <msg-automsgs-msgs-nav-msgs-costmapmetadata>` | — | 请求的代价地图元数据 † |

(msg-automsgs-srvs-getcostmap-response)=
### Response

完整名 `automsgs.srvs.GetCostmap.Response`；定义于 `srvs/get_costmap.proto:27`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map` | {ref}`automsgs.msgs.nav_msgs.Costmap <msg-automsgs-msgs-nav-msgs-costmap>` | — | 代价地图 † |

## `srvs/get_map.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-getmap)=
### GetMap

完整名 `automsgs.srvs.GetMap`；定义于 `srvs/get_map.proto:22`。

Service to get the current occupancy grid map.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-getmap-request)=
### Request

完整名 `automsgs.srvs.GetMap.Request`；定义于 `srvs/get_map.proto:24`。

Empty request.

该消息没有字段。

(msg-automsgs-srvs-getmap-response)=
### Response

完整名 `automsgs.srvs.GetMap.Response`；定义于 `srvs/get_map.proto:27`。

Response containing the current map.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map` | {ref}`automsgs.msgs.map_msgs.OccupancyGrid <msg-automsgs-msgs-map-msgs-occupancygrid>` | — | 占据栅格 † |

## `srvs/get_plan.proto`

包：`automsgs.srvs`。5 个消息、1 个枚举。

(msg-automsgs-srvs-getplan)=
### GetPlan

完整名 `automsgs.srvs.GetPlan`；定义于 `srvs/get_plan.proto:23`。

Service to get a plan from the current position to a goal pose.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-getplan-status)=
### 枚举 Status

完整名 `automsgs.srvs.GetPlan.Status`；定义于 `srvs/get_plan.proto:26`。

Provenance additions are optional on the wire; old field numbers are stable. Unknown/default status must never be interpreted as certified success.

| 值 | 数值 |
|---|---|
| `UNSPECIFIED` | 0 |
| `SUCCESS` | 1 |
| `UNAVAILABLE` | 2 |
| `INVALID_REQUEST` | 3 |
| `NO_ROUTE` | 4 |
| `CANCELED` | 5 |
| `UNSUPPORTED` | 6 |
| `INTERNAL_ERROR` | 7 |

(msg-automsgs-srvs-getplan-observationprefix)=
### ObservationPrefix

完整名 `automsgs.srvs.GetPlan.ObservationPrefix`；定义于 `srvs/get_plan.proto:38`。

Independent incorporated sequence numbers; publication time is not evidence.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `present` | `uint32` | — | Bit 0: LiDAR; bit 1: RGB-D. |
| 2 | `lidar_sequence` | `uint64` | — | 激光观测序号 † |
| 3 | `rgbd_sequence` | `uint64` | — | RGB-D 观测序号 † |

(msg-automsgs-srvs-getplan-graphevidence)=
### GraphEvidence

完整名 `automsgs.srvs.GetPlan.GraphEvidence`；定义于 `srvs/get_plan.proto:45`。

Copied from the actual persistent graph used by this request.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `frame_id` | `string` | — | 证据所在坐标系 † |
| 2 | `map_epoch` | `uint64` | — | 地图世代 † |
| 3 | `geometry_revision` | `uint64` | — | Actual version consumed by the graph. |
| 4 | `observation_watermark` | `uint64` | — | Diagnostic only. |
| 5 | `observation_cut` | {ref}`ObservationPrefix <msg-automsgs-srvs-getplan-observationprefix>` | — | 观测截断序号 † |
| 6 | `observation_baseline` | {ref}`ObservationPrefix <msg-automsgs-srvs-getplan-observationprefix>` | — | 观测基线序号 † |
| 7 | `observation_recovery_generation` | `uint64` | — | 恢复世代号 † |

(msg-automsgs-srvs-getplan-request)=
### Request

完整名 `automsgs.srvs.GetPlan.Request`；定义于 `srvs/get_plan.proto:56`。

Request specifying start, goal and tolerance.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `start` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 起点 † |
| 2 | `goal` | {ref}`automsgs.msgs.geometry_msgs.PoseStamped <msg-automsgs-msgs-geometry-msgs-posestamped>` | — | 终点 † |
| 3 | `tolerance` | `float` | — | 目标容差，米 † |
| 4 | `planner_id` | `string` | — | 规划器插件 id † |
| 5 | `request_id` | `string` | — | Opaque token echoed exactly, including failures. |
| 6 | `evidence_only` | `bool` | — | Refresh/read graph provenance without finding a route. |
| 7 | `timeout_ms` | `uint32` | — | Server work budget; bounded by the server. |
| 8 | `require_graph_evidence` | `bool` | — | Fail if the selected plugin cannot certify it. |

(msg-automsgs-srvs-getplan-response)=
### Response

完整名 `automsgs.srvs.GetPlan.Response`；定义于 `srvs/get_plan.proto:68`。

Response containing the planned path, if found.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `plan` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 规划路径 † |
| 2 | `request_id` | `string` | — | 请求标识 † |
| 3 | `planner_id` | `string` | — | 实际使用的规划器 † |
| 4 | `status` | {ref}`Status <msg-automsgs-srvs-getplan-status>` | — | 状态码与说明 † |
| 5 | `error_msg` | `string` | — | 错误说明 † |
| 6 | `length` | `double` | — | Metres; meaningful only for a successful route. |
| 7 | `used_grid_fallback` | `bool` | — | 是否退回栅格规划 † |
| 8 | `graph_evidence` | {ref}`GraphEvidence <msg-automsgs-srvs-getplan-graphevidence>` | — | 图证据 † |

## `srvs/is_path_valid.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-ispathvalid)=
### IsPathValid

完整名 `automsgs.srvs.IsPathValid`；定义于 `srvs/is_path_valid.proto:22`。

Check whether a path is collision-free given cost thresholds.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-ispathvalid-request)=
### Request

完整名 `automsgs.srvs.IsPathValid.Request`；定义于 `srvs/is_path_valid.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `path` | {ref}`automsgs.msgs.nav_msgs.Path <msg-automsgs-msgs-nav-msgs-path>` | — | 待检查路径 † |
| 2 | `max_cost` | `uint32` | — | 允许的最大代价 † |
| 3 | `consider_unknown_as_obstacle` | `bool` | — | 未知格是否按障碍处理 † |
| 4 | `strict_validation` | `bool` | — | Require valid localization and include near-field costs. |
| 5 | `check_from_start` | `bool` | — | Validate the entire unsent path instead of its forward remainder. |

(msg-automsgs-srvs-ispathvalid-response)=
### Response

完整名 `automsgs.srvs.IsPathValid.Response`；定义于 `srvs/is_path_valid.proto:33`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `is_valid` | `bool` | — | 路径是否有效 † |
| 2 | `invalid_pose_indices` | `int32` | repeated | 越界位姿的下标 † |
| 3 | `strict_validation_performed` | `bool` | — | False on legacy servers or if a strict check could not be performed. |

## `srvs/load_map.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-loadmap)=
### LoadMap

完整名 `automsgs.srvs.LoadMap`；定义于 `srvs/load_map.proto:22`。

Service to load a map from a URL.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-loadmap-request)=
### Request

完整名 `automsgs.srvs.LoadMap.Request`；定义于 `srvs/load_map.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_url` | `string` | — | URL of map resource: file:// or package:// style. |

(msg-automsgs-srvs-loadmap-response)=
### Response

完整名 `automsgs.srvs.LoadMap.Response`；定义于 `srvs/load_map.proto:28`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | `uint32` | — | Result code (semantics same as original ROS service). |
| 2 | `map` | {ref}`automsgs.msgs.map_msgs.OccupancyGrid <msg-automsgs-msgs-map-msgs-occupancygrid>` | — | 载入的占据栅格 † |

## `srvs/move_agent.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-moveagent)=
### MoveAgent

完整名 `automsgs.srvs.MoveAgent`；定义于 `srvs/move_agent.proto:23`。

Move one agent among a full snapshot (HuNav ``/move_agent``).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-moveagent-request)=
### Request

完整名 `automsgs.srvs.MoveAgent.Request`；定义于 `srvs/move_agent.proto:24`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `current_agents` | {ref}`automsgs.msgs.hunav_msgs.Agents <msg-automsgs-msgs-hunav-msgs-agents>` | — | 当前所有智能体 † |
| 2 | `robot` | {ref}`automsgs.msgs.hunav_msgs.Agent <msg-automsgs-msgs-hunav-msgs-agent>` | — | 机器人本体 † |
| 3 | `agent_id` | `int32` | — | 要移动的智能体编号 † |
| 4 | `dt` | `double` | — | 时间步，秒 † |

(msg-automsgs-srvs-moveagent-response)=
### Response

完整名 `automsgs.srvs.MoveAgent.Response`；定义于 `srvs/move_agent.proto:31`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `updated_agent` | {ref}`automsgs.msgs.hunav_msgs.Agent <msg-automsgs-msgs-hunav-msgs-agent>` | — | 更新后的智能体 † |
| 2 | `success` | `bool` | — | 是否成功 † |
| 3 | `message` | `string` | — | 说明 † |

## `srvs/save_map.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-savemap)=
### SaveMap

完整名 `automsgs.srvs.SaveMap`；定义于 `srvs/save_map.proto:20`。

Formerly nav2_msgs/srv/; now automsgs.srvs.SaveMap

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-savemap-request)=
### Request

完整名 `automsgs.srvs.SaveMap.Request`；定义于 `srvs/save_map.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map_url` | `string` | — | 保存位置 † |

(msg-automsgs-srvs-savemap-response)=
### Response

完整名 `automsgs.srvs.SaveMap.Response`；定义于 `srvs/save_map.proto:25`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `result` | `uint32` | — | 结果码 † |

## `srvs/self_test.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-selftest)=
### SelfTest

完整名 `automsgs.srvs.SelfTest`；定义于 `srvs/self_test.proto:22`。

Service to perform a self-test and return aggregated diagnostic status.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-selftest-request)=
### Request

完整名 `automsgs.srvs.SelfTest.Request`；定义于 `srvs/self_test.proto:23`。

该消息没有字段。

(msg-automsgs-srvs-selftest-response)=
### Response

完整名 `automsgs.srvs.SelfTest.Response`；定义于 `srvs/self_test.proto:25`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `id` | `string` | — | 测试标识 † |
| 2 | `passed` | `int32` | — | 通过的用例数 † |
| 3 | `status` | {ref}`automsgs.msgs.diagnostic_msgs.DiagnosticStatus <msg-automsgs-msgs-diagnostic-msgs-diagnosticstatus>` | repeated | 各用例诊断状态 † |

## `srvs/set_bool.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-setbool)=
### SetBool

完整名 `automsgs.srvs.SetBool`；定义于 `srvs/set_bool.proto:20`。

Service to set a boolean value (e.g. enable/disable hardware).

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-setbool-request)=
### Request

完整名 `automsgs.srvs.SetBool.Request`；定义于 `srvs/set_bool.proto:21`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `data` | `bool` | — | 要写入的布尔值 † |

(msg-automsgs-srvs-setbool-response)=
### Response

完整名 `automsgs.srvs.SetBool.Response`；定义于 `srvs/set_bool.proto:25`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `success` | `bool` | — | 是否成功 † |
| 2 | `message` | `string` | — | 说明 † |

## `srvs/set_map.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-setmap)=
### SetMap

完整名 `automsgs.srvs.SetMap`；定义于 `srvs/set_map.proto:23`。

Service to set a new 2D map and its initial pose.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-setmap-request)=
### Request

完整名 `automsgs.srvs.SetMap.Request`；定义于 `srvs/set_map.proto:24`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `map` | {ref}`automsgs.msgs.map_msgs.OccupancyGrid <msg-automsgs-msgs-map-msgs-occupancygrid>` | — | 要设置的占据栅格 † |
| 2 | `initial_pose` | {ref}`automsgs.msgs.geometry_msgs.PoseWithCovarianceStamped <msg-automsgs-msgs-geometry-msgs-posewithcovariancestamped>` | — | 设置后的初始位姿及协方差 † |

(msg-automsgs-srvs-setmap-response)=
### Response

完整名 `automsgs.srvs.SetMap.Response`；定义于 `srvs/set_map.proto:29`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `success` | `bool` | — | 是否成功 † |

## `srvs/trigger.proto`

包：`automsgs.srvs`。3 个消息、0 个枚举。

(msg-automsgs-srvs-trigger)=
### Trigger

完整名 `automsgs.srvs.Trigger`；定义于 `srvs/trigger.proto:20`。

Generic trigger service with no request fields.

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `request` | `Request` | — | 服务请求 † |
| 2 | `response` | `Response` | — | 服务响应 † |

(msg-automsgs-srvs-trigger-request)=
### Request

完整名 `automsgs.srvs.Trigger.Request`；定义于 `srvs/trigger.proto:21`。

该消息没有字段。

(msg-automsgs-srvs-trigger-response)=
### Response

完整名 `automsgs.srvs.Trigger.Response`；定义于 `srvs/trigger.proto:23`。

| 号 | 字段 | 类型 | 标签 | 说明 |
|---|---|---|---|---|
| 1 | `success` | `bool` | — | 是否成功 † |
| 2 | `message` | `string` | — | 说明 † |
