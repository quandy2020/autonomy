# 使用方式、参数配置与验证

## 1. 独立调用与对接 `behavior::Navigation`

```cpp
#include "autonomy/planning/behavior/navigation.hpp"
#include "autonomy/prediction/common/prediction_visualizer.hpp"
#include "autonomy/prediction/prediction_server.hpp"

namespace p = autonomy::prediction;
namespace b = autonomy::planning::behavior;

auto pred_server =
    std::make_shared<p::PredictionServer>(p::DefaultPredictionOptions());

// 1. 感知回调线程持续喂入 nav_msgs::Agents
// pred_server->UpdateAgents(agents_msg);

// 2. 控制/规划线程在 Navigation::Snapshot 中拉取多模态预测
b::Navigation::Snapshot snapshot_cb =
    [pred_server, map_provider](const b::Navigation::Pose& pose,
                                b::Request& req)
        -> std::shared_ptr<const b::Navigation::Map> {
    p::PredictionSnapshot snap;
    const double now = pose.header().stamp().sec() +
                       pose.header().stamp().nanosec() * 1e-9;
    if (!pred_server->Predict(now, pose.pose().position().x(),
                              pose.pose().position().y(), snap)) {
        return nullptr;  // 感知超时或未就绪 -> 触发安全全停
    }
    req.observation_time = snap.observation_time;
    for (auto& agent : snap.agents) {
        req.predictions.push_back(
            b::AgentModes{std::move(agent.modes), std::move(agent.weights)});
    }
    // 可选：导出 autoviz 可视化 MarkerArray
    // auto markers = p::PredictionVisualizer::ToMarkerArray(snap, 3.0);
    return map_provider();
};
```

---

## 2. `prediction_options.proto` 参数全表

所有字段均为 `proto3 optional`，未设置时由 `ResolvePredictionOptions()` 填充以下默认值（配置文件位于 [`conf/prediction.pb.txt`](../conf/prediction.pb.txt)）：

| 字段 | 默认值 | 单位/范围 | 说明 |
| --- | --- | --- | --- |
| `planning_frame` | `"map"` | string | 规划固定坐标系（非空且不匹配时拒绝输入） |
| `frequency_hz` | `10.0` | Hz | 预测流水线名义更新频率 |
| `history_window_sec` | `1.0` | s | 消失目标轨迹过期清理窗口 |
| `stale_timeout_sec` | `0.5` | s | 感知最大允许延迟，超时后 `IsHealthy()` 返回 `false` |
| `velocity_alpha` | `0.4` | `(0, 1]` | 速度指数滤波平滑系数（越大响应越快，越小越平滑） |
| `lateral_spread_rad` | `0.35` | rad | 左右偏航意图假设的旋转半角（约 20°） |
| `min_moving_speed` | `0.05` | m/s | 低于此速度视为静止目标（仅生成单模态） |
| `default_agent_radius` | `0.25` | m | 输入 `Agent::radius <= 0` 时的默认圆盘半径 |
| `yield_speed_scale` | `0.35` | `(0, 1]` | 礼让/减速意图模式的速度缩放系数 |
| `max_agent_speed` | `5.0` | m/s | 动态主体合理速度上限，用于钳位跟踪器瞬时速度毛刺 |
| `stationary_start_speed` | `0.4` | m/s (`>= 0`) | 静止主体沿其朝向 `yaw` 突然起步假设的速度（`0` 关闭双模态） |
| `stationary_start_prob` | `0.2` | `[0, 0.5]` | 静止主体突然起步的先验概率 |
| `agents_topic` | `"/agents"` | string | 组件输入动态主体通道（需与 `dag/prediction.dag` 中 `readers.channel` 一致） |
| `odom_topic` | `"/odom"` | string | 自车里程计输入通道，用于意图评估获取自车坐标 |
| `predicted_agents_topic` | `"/prediction/agents"` | string | 多模态预测输出通道（`nav_msgs::Agents`，置空关闭） |
| `markers_topic` | `"/prediction/markers"` | string | autoviz 预测射线可视化通道（`visualization_msgs::MarkerArray`，置空关闭） |
| `visualization_horizon_sec` | `3.0` | s (`> 0`) | 可视化预测射线绘制时域 |

---

## 3. Autolink 组件启动（`launch` / `dag`）

`autonomy/prediction` 提供标准 Autolink 组件 [`PredictionComponent`](../prediction_component.hpp)（动态库 `libprediction_component`）、DAG 描述 [`dag/prediction.dag`](../dag/prediction.dag) 与启动配置 [`launch/prediction.launch`](../launch/prediction.launch)：

```bash
# 方式一：通过 autolink_launch 启动（推荐）
export PATH=$PWD/build/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/prediction/launch
autolink_launch prediction.launch
# 或: autolink launch start prediction.launch

# 方式二：直接通过 mainboard 加载 DAG
mainboard -d autonomy/prediction/dag/prediction.dag
```

---

## 4. 构建与单元测试

- **CMake**：开启 `AUTONOMY_BUILD_PREDICTION=ON` 与 `BUILD_TEST=ON` 后构建并运行 `prediction.server_test`。
- **Bazel**：构建库目标 `//autonomy/prediction:autonomy_prediction`。
- **测试覆盖（[`prediction_server_test.cpp`](../prediction_server_test.cpp)）**：默认构造与未就绪健康状态、`PredictionOptions` 序列化往返、多模态 4 意图输出与单调时间戳/超时健康契约、有限差分速度估计与轨迹过期清理、速度毛刺钳位与 `PredictionVisualizer` `MarkerArray` 导出。
