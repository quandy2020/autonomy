# 使用方式、参数配置与验证

## 1. 独立调用 `PomdpPlanner`

```cpp
#include "autonomy/planning/behavior/pomdp.hpp"

namespace b = autonomy::planning::behavior;

b::Options options = b::DefaultOptions();
options.set_model_yielding(true);
options.set_corridor_radius(0.02);
options.set_ssc_max_inflate(0.15);
options.set_wheel_base(0.45);
options.set_max_yaw_acceleration(2.5);

b::PomdpPlanner planner(options);

b::Request req;
req.robot.position = b::Prediction::MakePoint(0.0, 0.0);
req.robot.yaw = 0.0;
req.robot.speed = 0.3;
req.local_goal = b::Prediction::MakePoint(3.0, 0.0);
req.ongoing = b::kFollow;
req.observation_time = 10.0;

b::AgentModes ped;
auto m0 = b::Prediction::MakeObstacle(1.5, -1.8, 0.0, 1.0, 0.15f);
auto m1 = b::Prediction::MakeObstacle(1.5, -1.8, 0.0, -1.0, 0.15f);
m0.set_id(1);
m1.set_id(1);
ped.modes = {m0, m1};
ped.weights = {0.3, 0.7};
req.predictions.push_back(std::move(ped));

const b::Decision decision = planner.Plan(req);
if (decision.status == b::kSuccess) {
    // 仅提交首步 sample 1，下一周期按实测状态重规划
    const b::State& next_step = decision.branches[0].trajectory[1];
    (void)next_step;
}
```

---

## 2. 接入 `ControllerServer`（限速 + 局部绕行路径双通道）

```cpp
#include "autonomy/control/controller_server.hpp"
#include "autonomy/planning/behavior/navigation.hpp"

namespace b = autonomy::planning::behavior;

auto nav = std::make_shared<b::Navigation>(options, std::move(snapshot_cb));

// 1. 必选：安装行为限速与应急制动闸门
controller_server.SetBehaviorLimit(
    [nav](const auto& path, const auto& pose, const auto& velocity) {
        return nav->SpeedLimit(path, pose, velocity);
    });

// 2. 可选：转发绕行 / C² 五次 Bézier 局部参考路径给底层跟踪控制器
controller_server.SetBehaviorPath(
    [nav](automsgs::msgs::nav_msgs::Path& out) {
        return nav->ReferencePath(out, /*samples_per_segment=*/4);
    });
```

---

## 3. `behavior.proto` `Options` 参数全表

所有字段均为 `proto3 optional`，未设置时由 `ResolveOptions()` 自动填充以下移动机器人默认值：

| 字段 | 默认值 | 单位/范围 | 说明 |
| --- | --- | --- | --- |
| `radius` | `0.3` | m (`> 0`) | 机器人圆形包络半径 |
| `margin` | `0.1` | m (`>= 0`) | 静态与动态额外安全裕度 |
| `max_speed` | `0.8` | m/s (`> 0`) | 最大前向线速度 |
| `acceleration` | `0.8` | m/s² (`> 0`) | 最大纵向加减速幅值 |
| `max_yaw_rate` | `1.5` | rad/s (`> 0`) | 最大角速度幅值 |
| `max_yaw_acceleration` | `0.0` | rad/s² (`>= 0`) | 角加速度上限（`0` 表示不限制） |
| `wheel_base` | `0.0` | m (`>= 0`) | 差速轮距 $W$，强制 $\|v\| + \frac{W}{2}\|\omega\| \le v_{\max}$（`0` 表示不限制） |
| `dt` | `0.1` | s (`> 0`) | 离散规划步长 |
| `steps` | `30` | `[2, 200]` | 规划时域步数（须覆盖首步后全停距离） |
| `max_shared_steps` | `10` | `[1, steps-1]` | 应急树共享主干最大步数 |
| `divergence` | `0.12` | m (`> 0`) | 分支分歧判定阈值 |
| `alpha` | `0.8` | `[0, 1)` | CVaR 置信度（尾部概率质量为 $1 - \alpha$；`0` 退化为期望） |
| `switch_cost` | `0.05` | `>= 0` | 语义动作切换滞回代价 |
| `refinement_iterations` | `3` | `[0, 10]` | MARC 树型 iLQR 最大迭代次数（`0` 仅用离散基线） |
| `max_scenarios` | `16` | `[1, 256]` | 引导分支最大展开场景数 |
| `improvement_tolerance` | `1e-6` | `> 0` | 线搜索接受更新的相对 CVaR 下降阈值 |
| `observation_sigma` | `0.2` | m (`> 0`) | 贝叶斯意图滤波观测位置标准差 |
| `model_yielding` | `false` | bool | 开启多智能体交互礼让扫掠建模 |
| `parallel_roots` | `false` | bool | 开启 `autonomy::common::ThreadPool` 并行根动作评估 |
| `corridor_radius` | `0.0` | m (`>= 0`) | 正值启用 C² 五次 Bézier 走廊平滑的基础半径 |
| `ssc_max_inflate` | `0.0` | m (`>= 0`) | 正值（且大于 `corridor_radius`）启用 EPSILON 四向各向异性 SSC 膨胀上限 |
| `latency` | `0.0` | s (`[0, dt*steps]`) | 感知到执行的时延前向位姿预测补偿 |
| `footprint_offsets` | `[]` | m (`\|d\| <= 5.0`) | 可选纵向多圆包络偏移列表（适配矩形长车身底盘；空表示以中心为圆心的单圆） |

---

## 4. 构建与回归验证

- **CMake**：开启 `BUILD_TEST=ON` 后构建并运行 `planning.pomdp_test`（26 项单元与基准测试）及 `control.behavior_limit_test`。
- **Bazel**：
  ```bash
  bazel test //autonomy/planning:pomdp_test //autonomy/control:behavior_limit_test
  ```

### 执行契约与常见失败模式

1. **仅在 `status == kSuccess` 时读取轨迹**；仅执行样本 `1`，并在每个 `dt` 从最新实测状态重规划。
2. **严禁混用 `scenarios` 与 `predictions`**，否则直接返回 `kInvalidInput`。
3. **传感器失效时不可传入空场景**：`Navigation::Snapshot` 异常时须返回空地图指针，触发安全全停。
4. **坐标系切换**：`Navigation` 在检测到 `frame_id` 变化时自动调用 `PomdpPlanner::Reset()` 清空旧信念；独立调用 `PomdpPlanner` 时须由调用方显式 `Reset()`。
