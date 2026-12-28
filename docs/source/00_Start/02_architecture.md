# 系统架构

一条「去 B 点」的指令从 gRPC 进入，经任务、规划、控制，变成 `/cmd_vel`。排障时沿这条链路找断点。安装见[安装构建指南](../01_Build/00_guide.md)，运行见[运行部署指南](../02_Run/00_guide.md)。

## 四层与进程

| 层 | 包含的域 | 换掉它要改什么 |
|---|---|---|
| 应用层 | `task`、navigator 编排 | 换流程只改行为树 |
| 决策层 | `planning`、`control` | 换算法只换插件 |
| 感知与状态层 | `localization`、`map`、`perception` | 换后端改配置 |
| 硬件层 | `autodriver`、`autosim` | 换硬件改驱动 |

层间不直接调用：决策层只读通道里的位姿与变换树。默认每个域一个进程，进程名即 `autonomy.<domain>`。

| 进程 | 职责 | 关键输出 |
|---|---|---|
| `autonomy.monitor` | 健康检查、看门狗 | 健康快照 |
| `autoloop.recorder` | 证据录制 | `.record` 文件 |
| `autonomy.localization` | SLAM 与位姿 | `map → odom` |
| `audio` | 语音 | 音频事件 |
| perception（DAG） | 检测、障碍 | 检测结果、障碍点云 |
| `autonomy.control` | 轨迹跟随 | `/cmd_vel` |
| `autonomy.planning` | 全局与局部规划 | `/plan` |
| `autonomy.task` | 任务与行为树 | 任务状态 |
| `autonomy.bridge` | 对外 gRPC | `:5005` |

`map` 没有独立进程，作为库被规划与控制加载。perception 由 mainboard 加载 `perception.dag`。`prediction` 目前只有接口与 `common/motion_model`。

## 七步链路

![一次导航的七个步骤：目标从 gRPC 进，速度从 control 出，第 6 步锁在 20 Hz](images/fig_nav_datapath.png)

| 步 | 动作 | 产出 |
|---|---|---|
| 1 | 下发目标 | `/goal_pose` |
| 2 | `task` 拆成导航请求 | 一次导航请求 |
| 3 | `planning` 读位姿与代价地图 | 可达性结论 |
| 4 | 全局规划 | `/plan` |
| 5 | 控制器求解 | 带时戳的轨迹 |
| 6 | `control` 以 20 Hz 输出 | `/cmd_vel` |
| 7 | 驱动或仿真消费速度 | `/odom` |

`controller_frequency: 20` 必须与 MPPI 的 `model_dt: 0.05` 一致，否则预测轨迹与执行错位。

任务层默认规划器是 `far_planner`（`task/conf/navigator.pb.txt`）。直接向 `PlannerServer` 发不带 id 的请求时，走 `planner.pb.txt` 的 `navfn_planner`。

主干通道：`/goal_pose` → `/compute_path_to_pose` → `/plan` → `/follow_path` → `/cmd_vel`，底盘回写 `/odom`。

```bash
autolink channel hz /goal_pose
autolink channel hz /plan
autolink channel echo /cmd_vel
autolink channel hz /odom
```

| 现象 | 环节 | 处理 |
|---|---|---|
| 目标通道无数据 | 1 | 检查下发方与任务层订阅 |
| 有目标无 `/plan` | 3–4 | 查 `/global_costmap` 是否为空 |
| 有 `/plan` 无 `/cmd_vel` | 5–6 | 查控制器插件与到达判定 |
| 有 `/cmd_vel` 无 `/odom` | 7 | 查驱动或仿真后端 |

## 代码位置

![仓库顶层八个目录，以及由根 CMakeLists 纳入构建的五个](images/fig_repo_map.png)

| 目录 | 内容 | 进构建 |
|---|---|---|
| `automsgs` | protobuf 消息与 RPC | 恒定 |
| `autolink` | IPC 运行时与 CLI | 恒定 |
| `autodriver` | 底盘与传感器 HAL | 恒定 |
| `automanip` | 机械臂 / 足式参考实现 | 默认 |
| `autoviz` | 可视化 | `BUILD_AUTOVIZ` |
| `autosim` | 多后端仿真 | 不进，独立运行 |
| `autoloop` | 数据闭环与录制 | 不进，随启动文件用 |
| `ansible` | 部署编排与交叉发布 | 不进，独立工具链 |

支撑目录：`autonomy/`（15 个域目录）、`cmake/`、`docker/`、`scripts/`、`docs/`、`benchmark/`。

同一个域三个名字：

| 写法 | 例子 | 用在哪 |
|---|---|---|
| `autonomy_<domain>` | `autonomy_planning` | CMake 目标、`Built target` |
| `autonomy::<domain>` | `autonomy::planning` | `target_link_libraries` |
| `autonomy.<domain>` | `autonomy.planning` | 可执行文件、launch 的 `binary` |

`autonomy.launch` 里 perception 写的是 `autonomy.perception`，但 CMake 没有这个二进制，主链路走 `perception.dag`。

## 改一处重编

域之间单向依赖。每域都直接链 `common` 与 `autonomy_proto`。

| 域 | 依赖 | 改了连带重编 |
|---|---|---|
| `transform` | 无 | `map`、`localization`、`planning`、`control`、`task` |
| `map` | `transform` | `planning`、`control`、`task` |
| `localization` | `transform` | 链它的可执行文件 |
| `planning` | `map`、`transform` | `task`、`system`、`bridge` |
| `control` | `map`、`transform` | `task`、`sensor`、`system`、`bridge` |
| `task` | `planning`、`control`、`map` | `system`、`bridge` |
| `bridge` | `system` | 桥接进程本身 |

改 `common` 或 proto 是全量重编。域开关前缀是 `AUTONOMY_BUILD_`，写成 `BUILD_PLANNING` 不会生效。

```bash
ls autonomy/
cmake -S . -B build/check -GNinja 2>&1 | grep -i 'autonomy domains'
grep -rn 'autocmake_binary(autonomy\.' autonomy/*/CMakeLists.txt
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `controller_frequency` | double，20 Hz（`controller.pb.txt`） | 控制周期 | 与 `model_dt` 不匹配即节拍错位 |
| `model_dt` | double，0.05 s | 预测步长 | 时间轴失真 |
| `default_planner_id` | string；任务层 `far_planner`，服务 `navfn_planner` | 全局规划器 | 两层各一个值，改一处不同步 |
| `goal_reached_tolerance` | double，0.20 m（不生效） | 应用层到点判定 | 生效的是 `xy_goal_tolerance` |
| `bt_loop_duration` | int，10 ms（不生效） | 行为树 tick 周期 | 周期由 `BtDefaults` 按树写死 |
| `build_depend` | package.xml 列表，Eigen3、glog、Threads、Ceres | 四项硬依赖 | 漏写则干净环境编不过 |
| `AUTONOMY_BUILD_MODULES` | CMake STRING，默认空 | 分号分隔指定只编哪几个模块 | 模块名写错时该域被静默跳过 |

下一章：[安装构建指南](../01_Build/00_guide.md)。
