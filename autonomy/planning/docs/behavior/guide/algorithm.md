# 算法设计与数学推导

本节先给出完整的端到端算法总流程与伪代码，再按求解顺序详细展开各子模块的数学模型与工程实现细节。

---

## 0. 端到端完整算法流程（EPSILON + MARC + SSC）

### 0.1 算法总流程图

```mermaid
flowchart TD
    S0["输入：机器人实测状态 x0、局部目标 g、上次动作 a_prev\n动态多模态预测 / 联合场景、静态占用图 MapCheck / ClearanceCheck"] --> S1

    S1["阶段 1：输入校验与场景准备\nInputValidator::ValidInput / Scene::Prepare\n• 校验物理极限与全停时域\n• 归一化场景权重并按可达性裁剪远处障碍"] --> S2

    S2["阶段 2：跨周期信念滤波\nBeliefFilter::Update\n• 基于相邻观测位置残差更新贝叶斯模式权重\n• 切换先验平滑 + 似然下界防止罕见意图坍缩"] --> S3

    S3["阶段 3：语义根并行展开（5 个根动作：Follow / Yield / Left / Right / Brake）\nautonomy::common::ThreadPool"] --> S4

    S4["阶段 3a：冲突优先引导分支\nGuidedBranching::Build\n• 按根动作预演最早冲突步排序主体\n• 预算内展开关键主体，其余保留可达模式占用并集"] --> S5

    S5["阶段 3b：EPSILON DCP-Tree 展开与全停回退认证\nRollout::Expand\n• 前缀复用生成 1+4(N-1) 条单次切换候选\n• 强制认证首步后全场景可刹停 fallback\n• 差速轮距/角加速度投影 + 多智能体相互礼让扫掠"] --> S6

    S6["阶段 3c：MARC 分支点确定与 CVaR 初选\nPolicySelector::Evaluate + Cvar::TailCost\n• 按场景分歧度估计共享主干 shared_steps\n• 构建非预期性场景树，按 CVaR_alpha 选离散种子"] --> S7

    S7["阶段 3d：MARC 双层风险感知应急优化\nContingencyOptimizer::Refine + RiccatiSolver::Backward\n• 外层：精确贪心 LP 更新尾部权重 q_j\n• 内层：树节点合并价值 + 固定制动段传播\n  + 静态墙体斥力梯度 + 箱约束障碍 + 自适应 LM 线搜索"] --> S8

    S8["阶段 4：确定性根动作归约\n按固定枚举顺序选取最低 CVaR 风险的根决策树"] --> S9

    S9{"corridor_radius > 0 ?"}
    S9 -- 否 --> S11["输出 Decision\n• 仅执行首步 sample 1\n• 下周期按实测状态滚动重规划\n• 持续阻塞触发 NeedsGlobalReplan()"]
    S9 -- 是 --> S10["阶段 5：EPSILON 各向异性 SSC + C² 五次 Bézier QP\nSscCorridor::Build + CorridorSmoother::Fit\n• 四向(+x,-x,+y,-y)各向异性膨胀安全立方体\n• 共享主干跨分支立方体求交集\n• 投影高斯-赛德尔求解最小加加速度五次曲线 + 连续角速度认证"] --> S11
```

### 0.2 核心算法伪代码（`Algorithm 1: Mobile EPSILON-MARC-SSC`）

```text
Algorithm 1: Receding-Horizon Mobile Behavior Planning (PomdpPlanner::Plan)
Input:  Robot state x_0 = (p_0, yaw_0, v_0, w_0), local goal g, ongoing action a_prev,
        dynamic predictions P (or joint scenarios S), static MapCheck & ClearanceCheck, Options O
Output: Contingency Decision D = (status, a*, cost, shared_steps, branches, fallback)

 1: if !ValidInput(request, O) or !Scene::Prepare(request, O, S) or !GuidedBranching::Validate() then
 2:     return Decision{kInvalidInput}
 3: if request.observation_time is present then
 4:     BeliefFilter::Update(request.predictions, O.observation_sigma, O.dt * O.steps)
 5:
 6: parallel for each root action a_0 in {kFollow, kYield, kLeft, kRight, kBrake} do
 7:     S_root ← (predictions non-empty) ? GuidedBranching::Build(a_0) : S
 8:     stop_idx ← Rollout::Expand(a_0, S_root, scripts)        // prefix reuse + fallback brake check
 9:     if stop_idx == scripts.size() then continue             // no safe emergency stop after step 1
10:     T ← PolicySelector::Evaluate(a_0, S_root, scripts, stop_idx)  // BranchTime + initial CVaR
11:     if T.status == kSuccess and |T.branches| >= 2 and O.refinement_iterations > 0 then
12:         topology ← TreeTopology(T, O.steps)                 // nonanticipativity ownership map
13:         μ ← 0.1                                             // Levenberg-Marquardt damping
14:         for iter = 1 .. O.refinement_iterations do
15:             q ← Cvar::TailWeights(T, O.alpha)               // exact discrete CVaR dual LP
16:             repeat
17:                 gains ← RiccatiSolver::Backward(topology, T, g, S_root, q, μ, ClearanceCheck)
18:                 if LineSearchForward(topology, T, gains, {1, 0.5, 0.25, 0.125}) improves CVaR then
19:                     accept trial tree; μ ← max(1e-3, 0.5 * μ); break
20:                 μ ← 4 * μ
21:             until μ > 100
22:     GuidedBranching::Label(T)                               // attach mode_indices (-1 = union)
23:     candidates[a_0] ← T
24:
25: D ← argmin_{a_0 in deterministic order} candidates[a_0].cost
26: if D.status == kSuccess and O.corridor_radius > 0 then
27:     SscCorridor::Build(D.branches, O, S_win, MapCheck)      // 4-dir anisotropic cube inflation
28:     IntersectSharedTrunkCubes(D, topology)                  // guarantee shared-trunk safety
29:     CorridorSmoother::SolveQuinticQP(D, O)                  // C2 minimum-jerk + curvature check
30: return D
```

---

## 1. 差速底盘动力学与控制投影（`model/motion`）

采用中点独轮车离散积分（步长 $\Delta t$）：

$$
x_{k+1} = x_k + \frac{v_k + v_{k+1}}{2}\Delta t \cos\!\left(\theta_k + \frac{\Delta\theta_k}{2}\right), \quad
y_{k+1} = y_k + \frac{v_k + v_{k+1}}{2}\Delta t \sin\!\left(\theta_k + \frac{\Delta\theta_k}{2}\right)
$$

$$
\theta_{k+1} = \theta_k + \Delta\theta_k, \qquad \omega_{k+1} = \frac{\Delta\theta_k}{\Delta t}
$$

在 `MotionModel::ClampControl` 中，对期望控制 $(v_{\text{des}}, \Delta\theta_{\text{des}})$ 依次投影到以下物理约束集合：
1. 角速度边界：$|\omega| \le \omega_{\max}$；
2. 角加速度边界（当 `max_yaw_acceleration > 0`）：$|\omega - \omega_k| \le \dot{\omega}_{\max}\Delta t$；
3. 线加速度边界：$v \in [\max(0, v_k - a_{\max}\Delta t),\; \min(v_{\max}, v_k + a_{\max}\Delta t)]$；
4. 差速轮速耦合（当 `wheel_base` $W > 0$）：$|v| + \frac{W}{2}|\omega| \le v_{\max}$（当最小减速后速度仍超限时同步缩减 $|\omega|$，保证双约束同时满足）。

---

## 2. 跨周期贝叶斯意图滤波（`belief/belief`）

对于带有单调时间戳 $t$ 和唯一正整数 `Agent::id` 的独立预测主体，给定上一周期各模式状态 $(p_k^{\text{prev}}, v_k^{\text{prev}})$ 与当前观测位置 $p^{\text{obs}}$，令 $\Delta t_{\text{obs}} = t - t_{\text{prev}}$，预测残差与似然为：

$$
e_k = \frac{\left\| p^{\text{obs}} - (p_k^{\text{prev}} + \Delta t_{\text{obs}} v_k^{\text{prev}}) \right\|_2}{\sigma_{\text{obs}}}, \qquad
\mathcal{L}_k = \max\!\left(10^{-6},\; \exp\!\left(-\frac{1}{2} e_k^2\right)\right)
$$

结合模式切换先验平滑（避免罕见意图概率永久坍缩为 0）：

$$
w_k^{\text{new}} \propto w_k^{\text{prior,obs}} \cdot \mathcal{L}_k \cdot \left(0.9\, w_k^{\text{prev}} + \frac{0.1}{M}\right)
$$

重复时间戳直接复用缓存权重（不重复计数），乱序时间戳被拒绝返回 `kInvalidInput`。

---

## 3. 冲突优先引导分支（`belief/branching`）

面对 $N$ 个多模态主体，完全笛卡尔积会导致场景数指数爆炸。`GuidedBranching::Build` 对每个语义根动作：
1. 沿根动作前向推演名义轨迹，计算每个主体 $j$ 的最早接近步 $t_{\text{conflict}}(j)$；
2. 按 $t_{\text{conflict}}(j)$ 升序排列主体；
3. 在 `max_scenarios` 预算内依次展开有冲突主体的模式，更新联合场景权重；
4. 超出预算或无冲突的主体不展开，但将其所有**可达模式**（经 `Scene::Reachable` 校验裁剪）并入每个场景的障碍物列表，输出 `mode_indices[j] = -1`。该策略保证即使大幅压缩分支数，也绝不遗漏任何潜在碰撞模式。

---

## 4. EPSILON DCP-Tree 展开与多智能体交互（`policy/rollout` & `model/motion`）

- **前缀复用**：每个根动作 $a_0$ 展开 $1 + 4(N - 1)$ 条单次切换脚本（持续 $a_0$ 或在步 $s \in [1, N-1]$ 切换至其余 4 个动作之一）。共享前缀只积分与碰撞检测一次，并首先校验首步后的全停回退脚本 `stop`（必须全场景无碰撞且末端速度为 0）。
- **相对运动扫掠与多智能体相互礼让**：每步在相对速度空间计算两圆盘精确最小间隙 `Scene::SweptGap`。开启 `model_yielding` 时，每个主体根据与自车及其他动态主体的预计最近接近距离（1 秒前视）按比例减速推进其 `AgentProgress::time`，同时**始终保留原始匀速扫掠**作为硬碰撞检查，防止乐观让行假设掩盖真实碰撞。

---

## 5. MARC 精确 CVaR 与自适应 LM 树型 iLQR（`policy/cvar`, `optimizer/riccati`, `optimizer/contingency`）

### 5.1 精确离散 CVaR 线性规划

给定场景分支概率 $p_j$ 与总损失 $J_j$，置信度 $\alpha \in [0, 1)$ 的尾部风险对偶形式为：

$$
\text{CVaR}_\alpha(J) = \max_{q} \sum_{j=1}^{M} q_j J_j \quad \text{s.t.} \quad 0 \le q_j \le \frac{p_j}{1-\alpha},\; \sum_{j=1}^{M} q_j = 1
$$

`Cvar::TailWeights` 按 $J_j$ 降序贪心分配概率质量 $q_j = \min(\text{rem},\; p_j / (1-\alpha))$，时间复杂度 $O(M \log M)$，支持原子概率切分。

### 5.2 树型 Riccati 反向递推与固定制动段传播

依据 `TreeTopology::Owner(i, j)` 将同一非预期性等价类内的子节点二次价值函数 $V_{i+1}$ 按尾部权重 $q_j$ 合并，除以节点总质量后叠加：
- 目标跟踪二次代理代价；
- 动态障碍物线性化斥力梯度（`AddObstacle`）；
- 静态地图距离场斥力势场（`AddStaticObstacle`，由 `Grid::Clearance` 提供单位外推法向量）；
- 控制边界软增广拉格朗日箱惩罚（接近 $a_{\max}\Delta t$ 或 $\omega_{\max}\Delta t$ 边界 95% 时激活）。

对 `kBrake` 节点，因前向固定执行最大制动（$\Delta u = 0$），反向仅通过状态转移矩阵 $V_i = A^\top V_{i+1} A$ 传播价值（不执行自由控制消除），避免梯度失真。

### 5.3 自适应 Levenberg-Marquardt 阻尼线搜索

外层迭代中，若回溯线搜索（步长 $\{1, 0.5, 0.25, 0.125\}$）在全场景可行且 CVaR 下降超过 `improvement_tolerance` 时接受更新并衰减阻尼 $\mu \leftarrow \max(10^{-3}, 0.5\mu)$；若全部步长被拒绝，则放大阻尼 $\mu \leftarrow 4\mu$（上限 $100$）重新求解反向增益，显著提升非凸避障区域的收敛鲁棒性。

---

## 6. EPSILON 各向异性时空走廊（SSC）与 C² 五次 Bézier QP（`optimizer/ssc_corridor`, `optimizer/corridor`）

1. **四向各向异性膨胀（`SscCorridor`）**：对每条分支的每段 $[t_i, t_{i+1}]$，以相邻轨迹点外扩 `corridor_radius / sqrt(2)` 为初始种子立方体；当 `ssc_max_inflate > corridor_radius` 时，沿 $(+x, -x, +y, -y)$ 四向独立分步膨胀，并验证整个立方体对静态 `MapCheck` 与动态障碍扫掠线段（`Box2d::DistanceTo(LineSegment2d)`）无碰撞。
2. **多分支共享主干求交**：对所有共享树段 $(i, j)$ 将各场景 SSC 立方体取空间交集，保证共享段走廊在所有场景下同时安全。
3. **五次 Bézier 最小加加速度 QP（`CorridorSmoother`）**：每段五次曲线由端点 $x_i, x_{i+1}$、切向速度 $v_i, v_{i+1}$ 与节点加速度 $a_i, a_{i+1}$ 唯一确定，4 个内部控制点为：

$$
P_1 = x_i + 0.2 v_i, \quad P_2 = x_i + 0.4 v_i + \frac{a_i}{20}, \quad P_3 = x_{i+1} - 0.4 v_{i+1} + \frac{a_{i+1}}{20}, \quad P_4 = x_{i+1} - 0.2 v_{i+1}
$$

利用五次 Bézier 凸包性质将 $P_1 \dots P_4$ 约束在各向异性立方体内（化为 $a_k$ 的箱约束），对对角占优的三对角最小加加速度海森矩阵执行投影高斯-赛德尔迭代，并在段内采样点验证连续角速度无尖点。任一分支认证失败则整树清空 `reference` 与 `corridor`，安全回退至离散轨迹。
