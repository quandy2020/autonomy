# EPSILON 与 MARC 论文对齐（移动机器人领域适配）

本模块融合了 HKUST 团队的两项代表性工作，并针对**无车道线、低速高机动、全向/差速底盘、稠密动态行人环境**完成了系统性重构：

- **EPSILON**（W. Ding et al., *EPSILON: An Efficient Planning System for Automated Vehicles in Highly Interactive Environments*, [arXiv:2108.07993](https://arxiv.org/pdf/2108.07993)）
- **MARC**（T. Li et al., *MARC: Multipolicy and Risk-aware Contingency Planning for Autonomous Driving*, [arXiv:2308.12021](https://arxiv.org/pdf/2308.12021)）

---

## 1. EPSILON 核心机制与移动机器人映射

| EPSILON 原论文模块 | 自动驾驶原设计 | 移动机器人适配实现 | 对应源码 |
| --- | --- | --- | --- |
| **DCP-Tree**（Domain-specific Closed-loop Policy Tree） | 沿车道的 `LK / LCL / LCR` + 纵向速度语义构成单次切换策略树 | 去除车道拓扑依赖，映射为前视目标相对坐标系下的 5 个语义动作：`kFollow`、`kYield`、`kLeft`、`kRight`、`kBrake`；前缀复用展开 $1 + 4(N-1)$ 条候选，并强制认证首步后全停 `fallback` | `policy/rollout.{hpp,cpp}` |
| **闭环交互前向仿真** | 周围车辆按 IDM / MOBIL 响应自车动作 | 差速底盘中点独轮车积分 + 角加速度/轮距耦合裁剪；`model_yielding` 开启时叠加他者对自车及他者之间的相互礼让减速扫掠，同时保留原始匀速扫掠作为硬安全底线 | `model/motion.{hpp,cpp}` |
| **EUDM 多线程并行评估** | OpenMP / 线程池并行展开各语义根动作 | 复用 `autonomy::common::ThreadPool` 与 `Task` 并行评估 5 个根动作，按固定动作枚举顺序归约结果以保证确定性 | `pomdp.{hpp,cpp}` |
| **SSC 时空语义走廊**（`ssc_map`） | 在 Frenet $(s, d, t)$ 三维栅格中 6 向膨胀安全立方体 | 在世界平面 $(x, y, t)$ 构造逐段种子立方体，通过 `ssc_max_inflate` 按 $(+x, -x, +y, -y)$ 四向独立各向异性膨胀；静态端用两阶段 `Grid::Free`，动态端复用 `common::math::Box2d::DistanceTo(LineSegment2d)` | `optimizer/ssc_corridor.{hpp,cpp}` |
| **SSC 分段五次 Bézier 优化**（`ssc_planner`） | 求解 5 阶分段 Bézier 最小加加速度 QP，凸包约束保证安全 | 共享主干 SSC 立方体跨分支求交集，以投影高斯-赛德尔法求解 C² 五次 Bézier 最小加加速度 QP，控制点 $P_1 \dots P_4$ 严格落入各向异性立方体，并校验段内连续角速度 | `optimizer/corridor.{hpp,cpp}` |

---

## 2. MARC 核心机制与移动机器人映射

| MARC 原论文模块 | 自动驾驶原设计 | 移动机器人适配实现 | 对应源码 |
| --- | --- | --- | --- |
| **策略条件化场景生成** | 针对不同候选策略展开关键交互主体的多模态意图 | `BeliefFilter` 按相邻帧观测位置残差更新贝叶斯模式权重；`GuidedBranching` 按首次冲突时间排序展开关键主体，未展开主体保留可达模式占用并集（`mode_indices[j] = -1`），绝不因预算裁剪而丢失碰撞风险 | `belief/belief.{hpp,cpp}`<br>`belief/branching.{hpp,cpp}` |
| **分支点确定（Branching Time）** | 基于前向可达状态分歧度确定共享主干步数 $t_b$ | `PolicySelector::BranchTime` 按场景最优后缀的位置与速度分歧估计 `shared_steps`，若延迟切换导致可行性丧失则自动前移分支点，保证全局可行 | `policy/risk.{hpp,cpp}` |
| **非预期性约束（Nonanticipativity）** | 场景树共享节点施加相同控制输入 | `TreeTopology` 按语义动作历史构建等价类归属映射 `Owner(step, branch)`，反向 Riccati 合并节点价值、前向线搜索与五次走廊共享节点控制 | `policy/topology.{hpp,cpp}` |
| **双层风险感知优化（CVaR）** | 外层求解 $\text{CVaR}_\alpha$ 对偶权重，内层执行场景树 iLQR | `Cvar::TailWeights` 精确求解有限支撑离散 CVaR 贪心 LP；`RiccatiSolver` 与 `ContingencyOptimizer` 交替执行尾权重更新与自适应 Levenberg-Marquardt 树型 iLQR，制动段按固定控制传播价值，并融合静态墙体斥力梯度与控制箱障碍 | `policy/cvar.{hpp,cpp}`<br>`optimizer/riccati.{hpp,cpp}`<br>`optimizer/contingency.{hpp,cpp}` |

---

## 3. 面向移动机器人领域的关键取舍

1. **坐标系**：放弃结构化道路 Frenet 坐标，全程采用单一固定世界平面坐标系（米、秒、弧度，逆时针航向为正），天然适配室内大厅、走廊、园区等非结构化环境。
2. **动态预测解耦**：不内置特定自动驾驶神经网络预测器，而是通过 `Request::scenarios`（联合场景）或 `Request::predictions`（独立主体多模态，使用 `automsgs::msgs::nav_msgs::Agent`）接收上游感知/预测结果。
3. **安全不变量优先**：首步控制与全停回退 `fallback` 强绑定；即使开启 `model_yielding`，任何假设他者让行的轨迹也必须通过原始匀速扫掠碰撞检查；走廊平滑任一分支认证失败即整树回退离散轨迹。
