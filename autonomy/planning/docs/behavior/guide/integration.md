# 与 `autonomy/planning` 系统的集成审视与适配指南

本文说明 `autonomy/planning/behavior` 作为 `autonomy/planning` 智能决策子模块的系统定位、已完成适配项，以及后续面向全栈部署的扩展建议。

---

## 1. 在 `autonomy/planning` 中的分层定位

`autonomy/planning` 原有模块聚焦于**静态/半动态全局路径搜索**（`NavFn`、`Dijkstra`、`Theta*`、`FAR Planner`、`TARE`）与路径几何后处理（`SimpleSmoother`）；`behavior/` 补齐了**全局路径与底层控制之间的中层交互式智能决策层**：

```mermaid
flowchart LR
    PS["PlannerServer\n(NavFn / Theta* / FAR / TARE)"] -- "全局 nav_msgs::Path" --> NAV["behavior::Navigation\n(EPSILON + MARC + SSC)"]
    PRED["autonomy/prediction\n(动态主体多模态预测)"] -- "nav_msgs::Agent / AgentModes" --> NAV
    MAP["Costmap2D / OccupancyGrid"] -- "不可变占用快照" --> NAV
    NAV -- "SpeedLimit + ReferencePath" --> CS["ControllerServer\n(FollowPath 跟踪插件)"]
    NAV -. "NeedsGlobalReplan()\n持续阻塞触发全局重规划" .-> PS
```

---

## 2. 已完成的系统适配项

| 适配维度 | 当前状态 | 实现位置 |
| --- | --- | --- |
| **统一配置入口** | 已将 `autonomy.planning.behavior.Options` 接入 `PlannerOptions`（字段 `19`），并在默认配置中添加 `behavior { ... }` 块 | [`proto/planning_options.proto`](../../../proto/planning_options.proto)<br>[`conf/planner.pb.txt`](../../../conf/planner.pb.txt) |
| **智能指针与工程宏规范** | `PomdpPlanner` 与 `Navigation` 已添加 `AUTONOMY_SMART_PTR_DEFINITIONS`，与 `PlannerServer`、`GlobalPlanner` 保持一致 | [`behavior/pomdp.hpp`](../../../behavior/pomdp.hpp)<br>[`behavior/navigation.hpp`](../../../behavior/navigation.hpp) |
| **构建系统双兼容** | CMake（`GLOB_RECURSE`）与 Bazel（`//autonomy/planning:autonomy_planning`、`pomdp_test`）均已完整纳管 | [`CMakeLists.txt`](../../../CMakeLists.txt)<br>[`BUILD.bazel`](../../../BUILD.bazel) |
| **控制闭环双通道** | `ControllerServer` 已支持 `SetBehaviorLimit`（安全限速/全停）与 `SetBehaviorPath`（转发绕行与五次 Bézier 局部路径） | [`control/controller_server.{hpp,cpp}`](../../../../control/controller_server.hpp) |
| **全局重规划反馈** | `Navigation` 提供 `ConsecutiveBlockedCycles()`、`NeedsGlobalReplan(threshold)` 与边沿触发的 `SetReplanCallback(cb, threshold)`，持续不可行或紧急制动时主动通知 `PlannerServer` / 行为树 | [`behavior/navigation.{hpp,cpp}`](../../../behavior/navigation.hpp) |
| **BehaviorTree v4 原生接入** | 新增 `BehaviorDecide` 动作节点、`BehaviorReplanRequired` 条件节点与交互导航行为树 `navigate_to_pose_behavior.xml`，已注册至 `tree_nodes_model.xml` | [`task/conf/behavior_tree/navigation/navigate_to_pose_behavior.xml`](../../../../task/conf/behavior_tree/navigation/navigate_to_pose_behavior.xml)<br>[`task/navigation/plugins/action/behavior_decide_action.cpp`](../../../../task/navigation/plugins/action/behavior_decide_action.cpp)<br>[`task/navigation/plugins/condition/behavior_replan_condition.cpp`](../../../../task/navigation/plugins/condition/behavior_replan_condition.cpp) |
| **动态预测桥接** | `Prediction::FillFromHuNavAgents()` 将 `automsgs::msgs::nav_msgs::Agents` 直接展开为保留 `Agent::id` 的多模态 `AgentModes` 并填充 `observation_time` | [`behavior/prediction.{hpp,cpp}`](../../../behavior/prediction.hpp) |
| **`Costmap2D` 零拷贝适配** | `detail::Grid::UpdateFromCostmap()` 直接读取 `Costmap2D::getCharMap()` 字节缓冲构造积分图与精确扫掠查询，无需构造 `OccupancyGrid` | [`behavior/model/grid.{hpp,cpp}`](../../../behavior/model/grid.hpp) |
| **`autoviz` 可视化输出** | `BehaviorVisualizer::ToMarkerArray()`（及 `Navigation::BuildMarkers()`）将多分支轨迹、应急制动 `fallback`、SSC 走廊立方体与 C² 五次 Bézier 曲线导出为 `visualization_msgs::MarkerArray` | [`behavior/visualizer.{hpp,cpp}`](../../../behavior/visualizer.hpp) |
| **基础设施复用** | 线程池、二维几何与角度归一化直接复用 `autonomy/common`，零重复定义 | [`autonomy/common/`](../../../../common/) |

---

## 3. `PredictionServer` 与 `Navigation::Snapshot` 标准接线

```cpp
// 在 Navigation::Snapshot 回调中直接拉取 PredictionServer 的多模态快照：
auto snapshot_cb = [pred_server, map_provider](
                       const b::Navigation::Pose& pose, b::Request& req)
    -> std::shared_ptr<const b::Navigation::Map> {
    autonomy::prediction::PredictionSnapshot snap;
    const double now = pose.header().stamp().sec() +
                       pose.header().stamp().nanosec() * 1e-9;
    if (!pred_server->Predict(now, pose.pose().position().x(),
                              pose.pose().position().y(), snap)) {
        return nullptr;  // 感知超时/异常时触发安全全停
    }
    req.observation_time = snap.observation_time;
    for (auto& agent : snap.agents) {
        req.predictions.push_back(
            b::AgentModes{std::move(agent.modes), std::move(agent.weights)});
    }
    return map_provider();
};
```

## 4. 整体完成度与实车部署清单

`autonomy/planning/behavior` 本身及其与 `PlannerServer`、`ControllerServer`、`Costmap2D`、`nav_msgs`、`autoviz` 的全部接口与文档均已闭环。实际部署到具体机器人/仿真场景时只需完成应用层接线与标定：
1. 在系统启动处将 `Navigation::SpeedLimit`、`Navigation::ReferencePath` 与 `Navigation::SetReplanCallback` 分别绑定到 `ControllerServer` 和任务行为树；
2. 订阅 `nav_msgs::Agents`（或未来的 `agent_msgs`）通过 `Prediction::FillFromHuNavAgents` 填充 `Navigation::Snapshot`；
3. 按实车底盘参数标定 `planner.pb.txt` 中 `behavior { ... }` 的 `wheel_base`、`max_yaw_acceleration`、`latency`、`alpha` 与 `ssc_max_inflate`。
