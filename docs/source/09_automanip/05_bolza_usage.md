# Bolza 上手与配置

`libbolza` 是独立 CMake 包，不依赖 autonomy、autocmake、autolink。这一页给装、配、写、跑四件事，
理论推导不在文档里。

## 安装

必选依赖：Eigen3、OpenMP、CppAD/Cg、Pinocchio、GLPK，以及配置期拉取的 BLASFEO 与 HPIPM。
可选 coal（机械臂自碰撞）与 ONNX Runtime（MPC-Net 推理）。C++17，没有 Boost。

```bash
git submodule update --init --recursive
cmake -S automanip/bolza -B build/bolza -DCMAKE_PREFIX_PATH=/path/to/cppad/prefix
cmake --build build/bolza -j"$(nproc)" --target bolza
```

| 选项 | 默认 | 作用 |
|---|---|---|
| `BOLZA_WITH_ONNX` | ON | 找到 SDK 就编入 ONNX |
| `BOLZA_WITH_HPIPM` | ON | SQP / IPM 的二次子问题 |
| `BOLZA_BUILD_TESTS` | OFF | 注册 GTest 目标 |
| `BOLZA_ROBOTIC_ASSETS_ROOT` | `examples/assets` | 单测与 demo 的 URDF 根 |

装好后其它工程 `find_package(bolza)` 即可链接；产物是 `libbolza` 加 `include/bolza/`。日志出现
`bolza: skipped` 说明缺依赖，先看是不是 CppAD 或 Pinocchio 没找到。

## 配置

配置是 `.info` 文件，走 `bolza::property_tree`，不是 YAML。模板在 `examples/cartpole/config/mpc/task.info`。

| 块 | 加载者 | 内容 |
|---|---|---|
| `<model>_parameters` | 示例代码 | 质量、几何、限幅 |
| `ddp` | `ddp::LoadSettings` | 迭代、线程、线搜索 |
| `mpc` | `mpc::LoadSettings` | 时域、频率、冷热启动 |
| `rollout` | `rollout::LoadSettings` | 积分器与步长 |

常改的五个字段：`ddp.maxNumIterations`（实时常设 1）、`ddp.nThreads`、`mpc.timeHorizon`、
`mpc.mrtDesiredFrequency`、`mpc.mpcDesiredFrequency`。键名以对应 `*_settings.hpp` 为准。

CppAD 的 `libraryFolder` 必须可写，多机器人不要共用；跟踪异常时删掉该目录会强制重新生成。

## 写一个问题

最短路径是照着双积分器教程改，不要从零搭。五个 API 就够：

| 步骤 | 调用 |
|---|---|
| 1 动力学 | `SetLinearDynamics(A, B)` |
| 2 二次代价 | `AddQuadraticCost(Q, R)`、`AddQuadraticFinalCost(Qf)` |
| 3 目标与初值 | `SetTarget(x_ref)`、`SetInitialState(x0)` |
| 4 开环求解 | `options.tf` 加 `Solve`，`mpc_steps` 保持 0 |
| 5 滚动 MPC | `mpc_steps` 设正值，再 `Solve` |

```cpp
#include <bolza/solver.hpp>

bolza::Problem problem;
problem.SetLinearDynamics(A, B);
problem.AddQuadraticCost(Q, R);
problem.AddQuadraticFinalCost(10.0 * Q);
problem.SetTarget(x_ref);
problem.SetInitialState(vector_t::Zero(n));

bolza::Solver::Options options;
options.tf = 3.0;
options.max_num_iterations = 20;
options.display = true;

bolza::Solver::Summary summary;
bolza::Solve(options, &problem, &summary);
```

`summary.ok` 判成败，`summary.u0` 取首控制，`summary.state_trajectory` 取轨迹。要滚动就再设
`options.mpc_steps`、`options.time_horizon`、`options.mrt_frequency_hz` 后重跑一次 `Solve`。

代价对 `u` 的 Hessian 必须正定，对 `x` 半正定；不满足时求解器直接报错，不会给你一个勉强解。

## 跑示例

| 示例 | 模型 | 可选求解器 |
|---|---|---|
| `bolza_tutorial_di` | 双积分器 | 固定 |
| `cartpole_demo` | 全动力学 | 固定 DDP |
| `ballbot_demo` | 全动力学 | `ddp`、`slp` |
| `quadrotor_demo` | 全动力学 | 固定 DDP |
| `legged_robot_demo` | 质心动力学 | `ddp`、`sqp`、`ipm` |

```bash
cmake --build <umbrella-build> -j"$(nproc)" --target bolza_tutorial_di cartpole_demo
bolza_tutorial_di
./cartpole_demo 400
```

求解器名当命令行参数传，非法名字退出码是 2。demo 用全局话题，一次只能跑一个。

## 排障

| 症状 | 原因 | 处置 |
|---|---|---|
| 首次启动极慢 | CppAD 在 `libraryFolder` 编译 | 正常，第二次起快；删目录可强制重生 |
| 跟踪发散 | 迭代太少或时域太长 | 加迭代、缩时域、降频率，开 `displayShortSummary` |
| SQP / IPM 的 QP 失败 | HPIPM 未编入或返回码异常 | 子模块初始化，开 `printSolverStatus` 看返回码 |
| 找不到 `bolza/...` 头 | 没链 `bolza` 目标 | include 根是 `automanip/bolza/` |
| 状态与输入的等式约束失败 | 对 `u` 的 Jacobian 不满秩 | 改成软约束 |
| 无画面 | 可视化配置或 `LD_LIBRARY_PATH` | demo 可空跑，先确认求解本身对 |

性能剖析先开 `ddp { displayShortSummary true }` 看库内分段耗时，再用 `perf record -g` 看整进程；
Release 构建加 `-march=native` 有明显收益。

下一章：[Autoloop 指南](../10_autoloop/00_guide.md)。
