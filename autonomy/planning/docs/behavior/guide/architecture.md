# 模块架构与目录设计

## 1. 设计原则

1. **配置与运行时分离**：[`autonomy/planning/proto/behavior.proto`](../../../proto/behavior.proto) 仅使用 `proto3` 定义可序列化参数消息 `Options`；所有高频热循环中的状态、场景、策略候选与决策树均采用原生 C++ `struct`（[`types.hpp`](../../../behavior/types.hpp)），避免 Protobuf 反射与重复分配开销。
2. **标准消息优先**：几何点、动态障碍、全局路径、位姿、速度与占用栅格直接复用 `automsgs`（`geometry_msgs::Point`、`nav_msgs::Agent`、`nav_msgs::Path`、`PoseStamped`、`TwistStamped`、`map_msgs::OccupancyGrid`）。
3. **复用 `autonomy/common`**：线程池、二维几何与角度归一化直接复用 `autonomy/common`，零重复实现。
4. **低耦合、高内聚分层**：每个模块拆分为独立 `.hpp` / `.cpp`，按领域职责归类为顶层入口 + 4 个功能子目录。

---

## 2. 目录与文件组织

```text
autonomy/planning/behavior/
├── types.hpp / types.cpp                # 公开 C++ struct（State, Request, Decision, SpatioTemporalCube 等）与 proto3 Options 默认解析
├── prediction.hpp / prediction.cpp      # automsgs Point / nav_msgs::Agent 构造工厂
├── pomdp.hpp / pomdp.cpp                # 顶层 PomdpPlanner（编排 Belief -> Branching -> Rollout -> MARC -> SSC）
├── navigation.hpp / navigation.cpp      # FollowPath 适配器（SpeedLimit 限速 + ReferencePath 局部路径 + 时延补偿）
├── pomdp_test.cpp                       # 26 项核心回归测试与单周期延迟微基准
│
├── model/                               # 【领域建模与环境校验】
│   ├── decision_types.hpp / .cpp        # 内部候选 Script 与 InputValidator 物理参数校验
│   ├── scene.hpp / .cpp                 # 场景归一化、Reachable 裁剪、相对运动扫掠距离 SweptGap
│   ├── grid.hpp / .cpp                  # 两阶段静态占用查询（O(1) 积分图 + 精确扫掠圆盘）与局部 Clearance 梯度
│   └── motion.hpp / .cpp                # 差速底盘控制投影（角加速度/轮距耦合）、中点积分、运动与交互损失
│
├── belief/                              # 【意图滤波与引导分支】
│   ├── belief.hpp / .cpp                # 跨周期贝叶斯模式权重滤波
│   └── branching.hpp / .cpp             # 按首次冲突时间展开关键动态主体，未展开模式保留可达占用并集
│
├── policy/                              # 【策略树展开与风险选择】
│   ├── rollout.hpp / .cpp               # EPSILON 单次切换 DCP-Tree 展开与前缀复用
│   ├── cvar.hpp / .cpp                  # 精确离散 CVaR 尾部概率质量线性规划
│   ├── risk.hpp / .cpp                  # 分支时间 BranchTime 估计与尾部风险策略选择
│   └── topology.hpp / .cpp              # 按语义动作历史索引的非预期性树拓扑 TreeTopology
│
└── optimizer/                           # 【连续轨迹树与时空走廊优化】
    ├── riccati.hpp / .cpp               # 树节点价值合并、固定制动段传播、静态斥力梯度与箱约束障碍
    ├── contingency.hpp / .cpp           # 自适应 Levenberg-Marquardt 阻尼树型 iLQR 应急优化
    ├── ssc_corridor.hpp / .cpp          # EPSILON 3D 时空语义走廊种子生成与四向各向异性膨胀
    └── corridor.hpp / .cpp              # 共享主干交集 + C² 五次 Bézier 最小加加速度 QP 与连续角速度认证
```

---

## 3. 分层依赖关系

```mermaid
flowchart TD
    CTRL["ControllerServer (autonomy/control)"] --> NAV["navigation.{hpp,cpp}"]
    NAV --> POMDP["pomdp.{hpp,cpp}"]
    NAV --> GRID["model/grid.{hpp,cpp}"]
    POMDP --> BELIEF["belief/{belief,branching}"]
    POMDP --> POLICY["policy/{rollout,cvar,risk,topology}"]
    POMDP --> OPT["optimizer/{riccati,contingency,ssc_corridor,corridor}"]
    BELIEF --> MODEL["model/{decision_types,scene,motion}"]
    POLICY --> MODEL
    OPT --> POLICY
    OPT --> MODEL
    MODEL --> TYPES["types.{hpp,cpp} + prediction.{hpp,cpp}"]
    TYPES --> PROTO["proto/behavior.proto (proto3 Options)"]
    POMDP -.复用.-> COMMON_TP["autonomy/common/thread_pool & task"]
    GRID -.复用.-> COMMON_GEO["autonomy/common/math/{box2d,line_segment2d,vec2d}"]
    OPT -.复用.-> COMMON_GEO
    POLICY -.复用.-> COMMON_ANG["autonomy/common/math/math_utils (AngleDiff)"]
```

---

## 4. 线程安全与实例边界

- **单流独占实例**：`PomdpPlanner` 跨周期持有 `BeliefFilter` 历史、`workspaces_` 缓冲与 `autonomy::common::ThreadPool`，**不支持**多个调用线程并发调用同一个 `PomdpPlanner::Plan()`。
- **根动作内部并行**：开启 `parallel_roots = true` 时，`PomdpPlanner` 内部使用持久化线程池并发评估 5 个语义根动作；每个根拥有独立 `workspaces_[i]`，且最终按确定性动作顺序提交最优树，保证串行与并行输出位级一致。
- **外部回调约束**：传入 `Plan()` 的 `MapCheck` 与 `ClearanceCheck` 在 `parallel_roots = true` 时必须为并发只读（`detail::Grid` 在 `Update()` 后全部查询方法均为 `const` 只读）。
