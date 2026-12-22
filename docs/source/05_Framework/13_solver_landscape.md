# 优化器地图：哪个求解器在跑哪一段

仓库里同时存在七套优化路径。它们不是同一个东西的七种配置，而是七份**各自独立**的实现，因为每个后端
都从不同上游移植而来。这一页把「谁在用哪个求解器」一次列清，避免在改某一段时找错库。

![七条优化路径：六条在用，一条无人调用](images/fig_solver_landscape.png)

左表是路径与求解器的对应关系，右上是这种分散状态的成因，右下是唯一一套「通用优化接口」长什么样。
底部四条是改代码前的定位提示。

## 问题与适用场景

| 你要改的东西 | 该动哪个求解器 | 别动哪个 |
|---|---|---|
| Cartographer 的扫描匹配权重 | Ceres 的代价函数与残差权重 | 不要以为它在用 ifopt |
| Atlas 的回环或局部 BA | g2o 的边与顶点 | 不是 `common/optimization` |
| Argus 的全局 PGO | GTSAM ISAM2；无 GTSAM 时回落稀疏 Gauss–Newton | 同上；两套后端类容易混 |
| Sando / NeuPAN 的约束求解 | DAQP（`common/math/miqp`） | 不是 Ceres |
| 机械臂轨迹优化 | Bolza（HPIPM + CppAD） | 与移动底盘无关 |
| 想统一成一套接口 | `common/optimization` 已有一层 | 但全仓无人 include |

## 七条路径

| 路径 | 求解器 | 依据 |
|---|---|---|
| Cartographer 扫描匹配与位姿图 | Ceres | `localization/cartographer` 下的 `ceres_scan_matcher`、`ceres_solver_options` |
| Atlas 局部 BA 与回环 | g2o | `atlas/common/optimization/g2o_types.*` 与 `optimizer.*` |
| Argus 全局 PGO | GTSAM ISAM2 → 稀疏 Gauss–Newton | `optimization/voxel/pose_graph.hpp` 头部注释；`voxel_slam.cpp` 与 `odometry.cpp` 都调 `Optimize(10)` |
| Argus 局部地图（`SolverKind` 那套） | GTSAM（缺省），创建失败回落 Eigen | `backend/pose_graph/pose_graph.hpp` 的 `kind` 缺省 `kGtsam`；`backend_runner.cpp` 是回落逻辑 |
| Sando 分层优化 / NeuPAN NRMP | DAQP | 两处都 include `common/math/miqp` |
| automanip 机械臂轨迹优化 | Bolza | `automanip/bolza` 自带 HPIPM 与 CppAD |
| `autonomy/common/optimization` | ifopt 移植 + Ipopt | 全仓无 include；`ipopt/` 仅在 `Ipopt_FOUND` 时编译 |

最后一行值得单独说明：它不是「备用方案」，而是**没有任何调用方**。`optimization/core` 会被编进
`autonomy_common`，`optimization/ipopt` 取决于本机是否找到 Ipopt——两者都编译通过，但仓库里没有一处
代码用到它们。

Argus 那两行要分清，它们不是同一套东西：

| 类 | 求解器选择方式 | 谁在用 |
|---|---|---|
| `optimization/voxel/pose_graph` | 编译期：`ARGUS_HAS_GTSAM` 决定 ISAM2 还是稀疏 Gauss–Newton | 生产 PGO：`voxel_slam.cpp`、`odometry.cpp` |
| `backend/pose_graph/pose_graph` | 运行期：`SolverKind` 枚举（`kEigen` / `kGtsam` / `kG2o`） | `SolverKind` 那一路；`BackendRunner` 只被 `pose_graph_test.cpp` 引用 |

第一行是收尾优化真正跑的那条路：`Optimize(int max_iterations = 10)`，两个生产调用点都传 `10`（默认值）。
它没有运行期枚举，选哪套求解器在**编译**时就定了。第二行是另一套更老的后端，构造函数收 `SolverKind`，
缺省 `kGtsam`；`BackendRunner` 里那句「创建失败就用 `kEigen`」是**回落**，不是「固定用 Eigen」。

这条差别在排查时很有用：如果 `ARGUS_USE_GTSAM` 没开，第一行会静默走稀疏 Gauss–Newton，日志里不会报错；
第二行则在 `CreateSolver` 返回空时回落到 Eigen。两者都表现为「编译通过、结果偏慢」，但一个改编译开关，
一个改构造参数。

## 为什么会有七套

把求解器统一改造一遍的收益，往往小于两边数值回归的成本。每个 SLAM 后端的优化层都与它的地图表示、
边缘化策略、稀疏结构绑在一起：把 Cartographer 的 Ceres 问题搬到 g2o，改的不只是几行 API，而是整个
残差装配方式。所以这一层的现实选择是：**统一接口，不统一实现**。

这也是为什么三个同名目录容易混：

| 路径 | 是什么 | 状态 |
|---|---|---|
| `autonomy/common/optimization/` | ifopt 风格的通用接口 + Ipopt 适配 | 无调用方 |
| `atlas/atlas/common/optimization/` | Atlas 自己的 g2o 封装（`optimizer`、`g2o_types`） | 在用 |
| `argus/argus/optimization/` | Argus 的求解器工厂（Eigen / g2o / GTSAM 三选一） | 在用 |

看到 `optimization` 这个词先确认是哪一层，同名不代表同一份代码。

## 唯一的一套通用接口

`common/optimization` 的设计是把问题拆成三类可独立定义的元素，再由框架拼装：

| 元素 | 负责 | 典型用法 |
|---|---|---|
| 变量集 `VariableSet` | 一组同质变量的值与上下界 | 样条系数、路点位置各成一组 |
| 成本项 `CostTerm` | 依赖若干变量集的标量代价 | 每项自己算残差与平方和 |
| 约束集 `ConstraintSet` | 依赖若干变量集的向量约束与上下界 | 等式与不等式约束分组 |

整体问题由框架拼接：堆变量成一个大向量、求和成本、堆约束成一个大向量。它能做到这一点的关键是
**Jacobian 按块提供**——每个成本项与约束集只负责自己对某个变量集的偏导块，变量集在总向量里换顺序时
这些块依然有效。上层求解器只需要一个 `Solve(Problem&)`，实现由 `IpoptSolver` 提供，选项通过
`SetOption(name, value)` 透传。

这套接口的好处是换求解器不动模型：模型写一次，Ipopt、SNOPT 都能接。代价是它的抽象层次与真实后端
的稀疏结构之间多了一层，而移植过来的 SLAM 后端已经深度绑定各自求解器，所以它至今没被接上。

## 使用指南

改某一段之前，先确认这段归谁：

1. 看目录：`cartographer/`、`atlas/`、`argus/`、`bolza/`、`math/miqp/` 各自独立。
2. 看配置：Cartographer 改 Lua 里的 `ceres_scan_matcher`；Argus 改 `SolverKind` 的取值。
3. 看依赖：CMake 里 `Ipopt_FOUND` 为假时 `optimization/ipopt/` 根本不参与编译，链接不到符号属正常。

想接入 `common/optimization` 时，最小路径是先写一个 `CostTerm` 子类，实现残差与它的 Jacobian 块，
再用 `Problem` 把变量集与成本项装配起来，最后交给 `IpoptSolver::Solve`。这套写法在 `core/*_test.cpp`
里有完整示例，可以直接当模板。

最小接入骨架，自带变量集与成本项（完整可跑版本见 `autonomy/common/optimization/test/test_vars_constr_cost.hpp`）：

```cpp
#include "autonomy/common/optimization/core/cost_term.hpp"
#include "autonomy/common/optimization/core/problem.hpp"
#include "autonomy/common/optimization/core/variable_set.hpp"
#include "autonomy/common/optimization/ipopt/ipopt_solver.hpp"

using namespace autonomy::common::optimization;

class PointVariables : public VariableSet {
 public:
  PointVariables() : VariableSet(2, "point") {}
  void SetVariables(const VectorXd& x) override { x_ = x; }
  VectorXd GetValues() const override { return x_; }
  VecBound GetBounds() const override {
    VecBound b(GetRows());
    for (auto& item : b) item = NoBound;
    return b;
  }
 private:
  VectorXd x_ = VectorXd::Zero(2);
};

class QuadraticCost : public CostTerm {
 public:
  QuadraticCost() : CostTerm("quadratic") {}
  double GetCost() const override {
    VectorXd x = GetVariables()->GetComponent("point")->GetValues();
    return 0.5 * (x - target_).squaredNorm();
  }
  void FillJacobianBlock(std::string var_set, Jacobian& jac) const override {
    if (var_set != "point") return;
    VectorXd x = GetVariables()->GetComponent("point")->GetValues();
    jac.coeffRef(0, 0) = x(0) - target_(0);
    jac.coeffRef(0, 1) = x(1) - target_(1);
  }
 private:
  Eigen::Vector2d target_{1.0, 2.0};
};

int main() {
  auto problem = std::make_shared<Problem>();
  problem->AddVariableSet(std::make_shared<PointVariables>());
  problem->AddCostSet(std::make_shared<QuadraticCost>());

  IpoptSolver solver;
  solver.SetOption("print_level", 0);
  solver.Solve(*problem);
  return 0;
}
```

`VariableSet` 必须同时实现 `SetVariables`、`GetValues` 与 `GetBounds`（纯虚函数，缺一个就是抽象类）。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 链接报 Ipopt 符号缺失 | 本机未找到 Ipopt，`ipopt/` 被排除在源码之外 | 装 Ipopt 或改用其他求解器 |
| 改了 `common/optimization` 但行为没变 | 没有任何模块调用它 | 改对应后端自己的优化层 |
| 在 Atlas 里找不到 ifopt 用法 | Atlas 用的是 `atlas/common/optimization` 的 g2o 封装 | 看错目录了 |
| Argus 位姿图求解器与预期不符 | `SolverKind` 缺省是 GTSAM，不是 g2o | 显式指定或用 `SolverAvailable` 判断 |
| 换求解器后结果差很多 | 两个求解器的收敛判据与初值策略不同 | 对齐容差与最大迭代数后再比 |

## 小结

优化层是「七套实现、零套统一」：Cartographer 带 Ceres，Atlas 带 g2o，Argus 在 Eigen、g2o、GTSAM 之间
按 `SolverKind` 选，Sando 与 NeuPAN 用 DAQP，机械臂用 Bolza。还有一套设计良好的通用接口
`common/optimization`（变量集 / 成本项 / 约束集 + Jacobian 块），编译得进库却没有任何调用方。改优化
相关代码时，先按目录与配置确认归谁，再动手。

## 延伸阅读

- 共享数学层里还有哪些库在跑：[共享数学与估计库](10_shared_math.md)
- Cartographer 的配准细节：[Cartographer 激光 SLAM](../06_Localization/07_cartographer/guide.md)
- Atlas 的跟踪与回环：[Atlas 视觉 / VIO SLAM](../06_Localization/08_atlas/guide.md)
- Argus 的体素地图与 GBA：[Argus 激光–惯性 Voxel-SLAM](../06_Localization/06_argus.md)

接下来读：[共享组件清单](14_shared_inventory.md)。
