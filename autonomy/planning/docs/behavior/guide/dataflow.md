# 单周期数据流与时序

## 1. 顶层闭环数据流（`ControllerServer` + `Navigation` + `PomdpPlanner`）

```mermaid
sequenceDiagram
    participant CS as ControllerServer
    participant NAV as Navigation
    participant GRID as detail::Grid
    participant POMDP as PomdpPlanner
    participant CTRL as Controller Plugin

    CS->>NAV: SpeedLimit(global_path, pose, velocity)
    NAV->>NAV: 校验时间戳/坐标系 & 时延前向预测(latency)
    NAV->>NAV: Snapshot(pose, request) 获取预测与不可变地图
    NAV->>GRID: Update(map) 构造/复用积分图
    NAV->>NAV: Target(path, robot, lookahead) 线段投影取前视点
    NAV->>POMDP: Plan(request, grid.Free, grid.Clearance)
    POMDP-->>NAV: Decision (status, action, branches, fallback, corridor, reference)
    NAV-->>CS: std::optional<double> speed_cap (无解或制动返回 nullopt)
    opt 已注册 SetBehaviorPath
        CS->>NAV: ReferencePath(local_ref)
        NAV-->>CS: 重采样后的 C² 五次 Bézier / 离散 nav_msgs::Path
        CS->>CTRL: SetPlan(local_ref)
    end
    CS->>CTRL: ComputeVelocityCommands(pose, velocity)
    CS->>CS: 按 speed_cap 与 FollowPathLimits 等比例限速并下发底盘
```

---

## 2. `PomdpPlanner::Plan()` 内部执行流水线

```mermaid
flowchart LR
    A["Request + MapCheck + ClearanceCheck"] --> B["InputValidator & Scene::Prepare\n(参数校验 / 权重归一化 / 可达性裁剪)"]
    B --> C["GuidedBranching::Validate\n& BeliefFilter::Update"]
    C --> D{"parallel_roots?"}
    D -- 是 --> E["autonomy::common::ThreadPool\n并行评估 5 个语义根动作"]
    D -- 否 --> F["串行评估 5 个语义根动作"]
    E --> G["按固定动作顺序选最低 CVaR 树"]
    F --> G
    G --> H{"corridor_radius > 0?"}
    H -- 是 --> I["SscCorridor 四向膨胀\n+ 共享主干交集\n+ CorridorSmoother 五次 QP"]
    H -- 否 --> J["输出 Decision"]
    I --> J
```

---

## 3. 单根动作评估步骤（`PomdpPlanner::EvaluateRoot`）

对每个根动作 $a_0 \in \{\text{kFollow}, \text{kYield}, \text{kLeft}, \text{kRight}, \text{kBrake}\}$：

1. **条件分支展开**：若输入为 `predictions`，调用 `GuidedBranching::Build(a_0, conditioned)` 按冲突时间构造根专属场景分布。
2. **DCP-Tree 展开**：`Rollout::Expand(a_0, scripts)` 复用前缀生成最多 $1 + 4(N-1)$ 条单次切换轨迹，首先验证首步后的全停回退 `stop`。
3. **风险策略选择**：`PolicySelector::Evaluate` 计算分支步数 `shared_steps`，为每个场景选择兼容最优后缀，并按 `Cvar::TailCost` 评分。
4. **应急轨迹树优化**：多场景且 `refinement_iterations > 0` 时，`ContingencyOptimizer::Refine` 构建 `TreeTopology`，交替执行 `Cvar::TailWeights`、带静态斥力梯度的 `RiccatiSolver::Backward` 与自适应 LM 前向线搜索，同时保持首步与 `fallback[1]` 一致。
5. **模式标注**：`GuidedBranching::Label(tree)` 按原始输入主体顺序写回 `Branch::mode_indices`（`-1` 表示占用并集）。
