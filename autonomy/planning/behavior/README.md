# 移动机器人行为决策

`PomdpPlanner` 为前进式圆形差速底盘选择局部行为。配置参数仅由
`autonomy/planning/proto/behavior.proto`（proto3 `Options`）定义，运行时数据结构位于
`behavior/types.hpp`（原生 C++ `struct`），几何与动态主体直接使用 `automsgs` 的双精度 `Point`
和 `nav_msgs::Agent`。模块依赖 Protobuf 和 Eigen，无 ROS 依赖。

## 连续规划

每个规划线程持有一个规划器实例，跨周期复用策略存储。每次传入同一时刻、同一固定坐标系下的实测状态、
路径前视点、上次执行的行为以及新的预测。地图回调使用当前周期不可变的地图快照。

```cpp
#include "autonomy/planning/behavior/pomdp.hpp"

namespace b = autonomy::planning::behavior;

class Navigation {
public:
    b::Decision Update(const b::State& robot, b::Action ongoing,
                       const b::Point& goal, const b::MapCheck& map) {
        b::Request request;
        request.robot = robot;
        request.local_goal = goal;
        request.ongoing = ongoing;
        b::AgentModes pedestrian;
        pedestrian.modes.push_back(b::Prediction::MakeObstacle(1, -1.8, 0, 1, 0.12f));
        pedestrian.modes.push_back(b::Prediction::MakeObstacle(1, -1.8, 0, -1, 0.12f));
        pedestrian.weights = {1.0, 3.0};
        request.predictions.push_back(std::move(pedestrian));
        return planner_.Plan(request, map);
    }

private:
    b::PomdpPlanner planner_;
};
```

上述示例用两种速度模拟同一行人未来横穿或离开。实际调用使用跟踪系统的 Agent，
位置取 `position.position`，速度取世界坐标系 `velocity.linear`，半径为米。
输入可选两种方式，不能混用。

- `scenarios` 提供完整联合预测。每个场景包含全部相关障碍，输出按输入顺序排列。
- `predictions` 为每个主体提供独立的模式和正权重。每个根策略按预计首次接近时间展开关键主体。
  其余主体按时间检查所有模式的占用并集。输出 `mode_indices` 按输入主体顺序记录模式下标，
  -1 表示使用并集。`max_scenarios` 只限制自动生成的场景数。

两者都为空表示没有动态障碍。传感器失效时不能用空场景代替有效观测。
`MapCheck` 接收起点、终点和含余量的半径，返回该段是否畅通。省略回调将跳过静态地图检查。

## 执行契约

- 只在 `status() == b::kSuccess` 时读取轨迹。各分支的样本 0 至 `shared_steps()` 一致。
  只提交样本 1，然后按 `dt` 更新观测并再次规划。预测分歧时间不保证实际意图届时可观测。
- `fallback()` 是相同首步后制动至停并保持的备选，仅对当前预测和地图有效。
  无可行解或输入无效时不输出控制量，调用方需接管。
- `next()` 和 `switch_step()` 描述离散种子，连续优化后的实际运动以轨迹为准。
  默认 30 步，间隔 0.1 秒。时域必须覆盖首步和最大速度制停过程。
  未建模角加速度、感知时延、打滑与跟踪误差，参数需根据底盘标定。

## 接入 FollowPath

已有的路径传递链将 PlannerServer 的 Path 送到 ControllerServer。适配器在每个控制周期
使用当前活动路径，先投影到最近线段，再沿路径取前视点。注册回调前须完成参数标定，
并确保控制周期与规划步长匹配。以下接线放在服务启动前。

```cpp
#include "autonomy/control/controller_server.hpp"
#include "autonomy/planning/behavior/navigation.hpp"

namespace b = autonomy::planning::behavior;

class BehaviorBinding {
public:
    static void Install(autonomy::control::ControllerServer& controller,
                        b::Options options, b::Navigation::Snapshot read) {
        auto nav = std::make_shared<b::Navigation>(std::move(options), std::move(read));
        controller.SetBehaviorLimit([nav](const auto& path, const auto& pose,
                                          const auto& velocity) {
            return nav->SpeedLimit(path, pose, velocity);
        });
    }
};
```

- `Snapshot` 根据当前 PoseStamped 填写 Request 的预测字段，并返回对应坐标系下的
  `std::shared_ptr<const automsgs::msgs::map_msgs::OccupancyGrid>`。地图须不可变，
  更新时换用新对象。快照提供方负责检查数据源健康状态和地图时效，异常时返回空指针。
- 动态预测必须设置 `observation_time`，单位为秒，时间基准与位姿一致。
  位姿与速度、预测的时间差均不得超过两个 `dt`。独立预测要求同一主体的模式使用相同的
  正整数 Agent ID，各主体 ID 唯一，模式顺序跨周期保持稳定。重复时间戳不重复累积证据，
  乱序时间戳会被拒绝。切换时间基准时应重置规划器或重建适配器。
- 地图使用占用概率 0 至 100，负值和大于等于 50 的单元均视为阻塞。
  Grid 为每个新快照构造积分图，采用两阶段查询：先以 $O(1)$ 积分图外接矩形快速放行，
  命中阻塞单元后再执行精确扫掠圆盘-栅格相交检测。越界、未知和非法输入均阻止运动。
- 回调可限制控制器速度，也可通过 `ReferencePath()` 导出最高概率分支的局部参考路径
  （启用 `corridor_radius` 时自动重采样 C² 五次 Bézier 曲线）。正上限与 FollowPath 原有限速取较小值，
  再按比例缩放平面速度和角速度。零上限仅允许原控制器已请求的纯旋转。无效结果、缺失快照或制动决策触发全停。
  底盘独立碰撞保护仍需运行。不安装回调时保持现有控制流程。

## 模块与目录结构

公开入口位于 `behavior/` 顶层（`types`、`prediction`、`pomdp`、`navigation`），内部实现按职责划分为四个子目录（线程池、几何距离与角度归一化直接复用 `autonomy/common`），声明与实现分别放在同名 `.hpp` 和 `.cpp` 中：

| 目录 | 模块类 | 职责 |
| --- | --- | --- |
| `model/` | `InputValidator`、`Scene`、`Grid`、`MotionModel` | 参数和场景校验、可达性裁剪、相对运动扫掠、两阶段精确静态占用查询（复用 `common::math::Box2d`/`LineSegment2d`）、含角加速度与轮距耦合的底盘积分 |
| `belief/` | `BeliefFilter`、`GuidedBranching` | 跨周期贝叶斯意图权重滤波、按首次冲突时间展开关键主体并保留可达占用并集 |
| `policy/` | `Rollout`、`Cvar`、`PolicySelector`、`TreeTopology` | 单次切换 DCP 展开与前缀复用（复用 `common::math::AngleDiff`）、精确离散 CVaR LP、分歧时间与风险选择、非预期性控制树拓扑 |
| `optimizer/` | `RiccatiSolver`、`ContingencyOptimizer`、`SscCorridor`、`CorridorSmoother` | 树节点合并价值、固定制动段传播、静态斥力梯度与箱约束障碍的自适应 LM 树型 iLQR；EPSILON 各向异性时空走廊（SSC）膨胀与 C² 五次 Bézier 最小加加速度平滑 |

`parallel_roots` 并行评估直接复用 `autonomy::common::ThreadPool` 与 `Task`，无需重复实现线程池。

[EPSILON](https://arxiv.org/pdf/2108.07993) 的 DCP 枚举参考本地版本 155f1b1 的
`util/eudm_planner`。每个首动作最多保留 1 + 4 × (steps − 1) 个序列。
`model_yielding` 开启时，基于机器人相对运动预测他者减速，保留原始匀速扫掠和响应后的扫掠。
这是简化的机器人与主体两两交互模型，未模拟其他主体相互之间的博弈。

`corridor_radius` 为正时，在最终轨迹周围检查加宽的时空管道，以盒约束投影高斯-赛德尔法
最小化五次参考曲线的积分平方加加速度（minimum jerk）。每一段的四个内部控制点存于 `reference`
（`QuinticSegment`），端点取对应的 `trajectory` 样本。保持共享段一致并检查控制点偏移。
任何一个分支无法通过几何检查时，全树只保留原离散参考。曲线只提供几何参考，未认证连续曲率、
角加速度或底盘跟踪能力。

[MARC](https://arxiv.org/pdf/2308.12021) 的风险优化采用移动机器人模型。
按总损失计算最差 1 − alpha 概率质量的权重，按控制历史合并各层 Riccati 价值，
制动段按固定控制传播价值函数，并结合自适应 Levenberg-Marquardt 阻尼与有界前向线搜索，
固定首步和制动回退。只接受所有场景可行且风险下降超过 `improvement_tolerance`
的更新。`refinement_iterations` 默认 3，设为 0 可比较离散基线。单场景只使用离散搜索。
预测由调用方提供，未复现原车道语义、训练网络、原始车辆代价和 SSC 求解器。

`parallel_roots` 默认关闭。开启后并行评估五个根动作，按固定顺序选择最低代价，
地图回调须保证并发只读。每个根独立持有候选缓存，异步任务创建仍有调度和内存开销。
同一规划器实例不支持调用方并发执行多个周期。

## 验证入口

CMake 开启 BUILD_TEST 后运行 `planning.pomdp_test`。同时启用 control 与 planning 时，
`control.behavior_limit_test` 用真实 ControllerServer、固定输出插件和内存传输检查命令路径。
Bazel 目标分别为 `//autonomy/planning:pomdp_test` 和 `//autonomy/control:behavior_limit_test`。
