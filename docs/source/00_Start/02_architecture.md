# 系统架构

一条「去 B 点」的指令进来后，经过哪些进程、哪些通道、哪些坐标变换，才变成底盘上的轮速。
这一页按「四层与九进程 → 七步链路 → 代码在哪 → 改一处重编」排，排障时沿链路找断点。

## 四层与九进程

分层决定改动面：换流程、换算法、换后端、换硬件，各只落在一层。

| 层 | 包含的域 | 换掉它要改什么 |
|---|---|---|
| 应用层 | `task`（任务状态机与行为树）、navigator 编排 | 换流程只改行为树 |
| 决策层 | `planning`（全局与局部规划）、`control`（路径跟随） | 换算法只换插件 |
| 感知与状态层 | `localization`（位姿）、`map`（代价地图）、`perception`（障碍） | 换后端改配置 |
| 硬件层 | `autodriver`（底盘/雷达/相机）、`autosim`（同构仿真） | 换硬件改驱动 |

对外只剩两类接口：应用层收 gRPC 命令与任务状态，决策层收 `Plan` 与轨迹、发 `/cmd_vel`；
感知与状态层给 `map → odom`、代价地图与检测，硬件层收发 `/cmd_vel`、`/odom` 与传感器通道。

层间不直接调用：决策层不 include 定位域的私有头文件，只读通道里的位姿与变换树。这条约束换来
单域替换（换 SLAM 不动规划）与单域回放（录一条通道就能复现问题）。

默认部署把每个域拉成一个进程，进程名即 `autonomy.<domain>`：

| 进程 | 主要职责 | 关键输出 |
|---|---|---|
| `autonomy.monitor` | 健康检查、看门狗 | 健康快照、`HazardLevel` |
| `autoloop.recorder` | 证据录制 | `.record` 文件 |
| `autonomy.localization` | SLAM 与位姿 | `map → odom`、地图、轨迹 |
| `audio` | 语音唤醒与播报 | 音频事件 |
| `perception`（DAG 组件） | 检测、分割、障碍 | 检测结果、障碍点云 |
| `autonomy.control` | 轨迹跟随 | `/cmd_vel` |
| `autonomy.planning` | 全局与局部规划 | `/plan`、`/global_costmap` |
| `autonomy.task` | 任务状态机与行为树 | 任务状态、目标 |
| `autonomy.bridge` | 对外 gRPC | `:5005` 上的 RPC |

三处例外：`map` 没有独立进程，作为库被规划与控制加载，代价地图在各自进程内实例化；perception
以 DAG 组件运行，由 mainboard 加载 `perception.dag`；`prediction` 只有接口，实际只有
`common/motion_model` 的三种运动模型可用。

进程间只有通道，没有共享全局状态。好处是故障隔离：控制进程崩溃不会带走定位；代价是每个进程
都要有自己的配置与日志上下文。

## 七步链路

![一次导航的七个步骤：目标从 gRPC 进，速度从 control 出，第 6 步锁在 20 Hz](images/fig_nav_datapath.png)

| 步 | 动作 | 产出 |
|---|---|---|
| 1 | 下发：gRPC 或任务通道写入目标 | `/goal_pose`（`PoseStamped`） |
| 2 | 拆解：`task` 把目标转成一次导航请求，交给行为树编排 | 一次导航请求 |
| 3 | 补全：`planning` 读当前位姿与全局代价地图，校验可达性 | 可达性结论 |
| 4 | 全局：按请求或默认规划器生成路径（任务层默认 `far_planner`） | `/plan`（`nav_msgs/Path`） |
| 5 | 局部：控制器按控制周期生成候选或求解 | 带时戳的轨迹 |
| 6 | 跟随：`control` 以 `controller_frequency: 20` 输出 | `/cmd_vel` |
| 7 | 执行：`autodriver` 或 `autosim` 消费速度并回写 | 轮速与里程计 |

第 6 步与频率强绑定：`controller_frequency: 20`（50 ms 一拍）必须与 MPPI 的 `model_dt: 0.05`
一致，否则预测轨迹与真实执行错位，表现为系统性超调或滞后。

第 4 步的「默认规划器」有两层，容易读成一个值：

| 层与取值 | 什么时候生效 |
|---|---|
| 探索与任务层 `far_planner` | 任务层发起导航时覆盖编译期默认，取自 `task/conf/navigator.pb.txt` |
| 规划服务本身 `navfn_planner` | 请求里没写规划器 id 时，取自 `planning/conf/planner.pb.txt` |

从任务层发起的一次导航走 FAR；直接向 `PlannerServer` 发不带 id 的请求走 NavFn。两者都在
`planner_plugins` 里注册过，差别只在谁选的：`navigation.cpp` 里 `navigator.default_planner_id()`
非空才覆盖编译期的 `navfn_planner`。

七步落到通道上是一条主干，靠名字串起来：

`/goal_pose` →（action）`/compute_path_to_pose` → `/plan` →（action）`/follow_path` → `/cmd_vel`，
底盘回写 `/odom`。定位的 `map → odom` 与感知的障碍点不在主干上，它们是规划前挂在 `planning` 上的
两路输入。

沿链路验证，四步走到底，某一步为零就停在那一步查：

```bash
autolink channel hz /goal_pose     # 1–2 目标是否进入
# 发一个目标后：
autolink channel hz /plan          # 3–4 路径是否产出
autolink channel echo /cmd_vel     # 5–6 速度是否输出
autolink channel hz /odom          # 7 执行层是否回写
```

| 现象 | 环节 | 处理 |
|---|---|---|
| 目标通道无数据 | 1 | 检查下发方与任务层订阅 |
| 有目标无 `/plan` | 3–4 | 查 `/global_costmap` 是否为空 |
| 有 `/plan` 无 `/cmd_vel` | 5–6 | 查控制器插件与到达判定 |
| 有 `/cmd_vel` 无 `/odom` | 7 | 查驱动或仿真后端 |
| 车动但轨迹贴墙 | 决策层 | 查代价地图膨胀参数 |

## 代码在哪

![仓库顶层八个目录，以及由根 CMakeLists 纳入构建的五个](images/fig_repo_map.png)

| 目录 | 内容 | 进构建 |
|---|---|---|
| `automsgs` | protobuf 消息与 RPC | 恒定 |
| `autolink` | IPC 运行时与 CLI | 恒定 |
| `autodriver` | 底盘与传感器 HAL | 恒定 |
| `automanip` | 机械臂 / 足式参考实现 | 默认 |
| `autoviz` | Qt6 + Ogre 可视化 | `BUILD_AUTOVIZ` |
| `autosim` | 多后端仿真 | 不进，独立运行 |
| `autoloop` | 数据闭环与录制 | 不进，随启动文件用 |
| `ansible` | 部署编排与交叉发布 | 不进，独立工具链 |

支撑目录：`autonomy/`（15 个域目录）、`cmake/`、`docker/`、`scripts/`、`docs/`、`benchmark/`。

读代码先过 `autonomy/common` → `automsgs/proto` → `autolink`，再进自己负责的域；跳过这三处
会遇到大量不认识的类型。

同一个域三个名字，写错不报错，只在链接或运行时暴露：

| 写法 | 例子 | 用在哪 |
|---|---|---|
| `autonomy_<domain>` | `autonomy_planning` | CMake 目标、日志里的 `Built target` |
| `autonomy::<domain>` | `autonomy::planning` | `target_link_libraries` 的依赖名 |
| `autonomy.<domain>` | `autonomy.planning` | 可执行文件、launch 里的 `binary` |

头注释里偶见 `autonomy::autonomy_<domain>`，那是旧写法，以各域 `CMakeLists.txt` 的
`add_library(autonomy::<domain> ALIAS …)` 为准。

出可执行文件的只有 `localization`（`autonomy.localization`、`autonomy.ekf`）、`planning`、
`control`、`task`、`system`（`autonomy.monitor`、`autonomy.ota`）、`bridge`，各自同名。
其余域只出库，由上面这些进程加载。

`autonomy.launch` 里 perception 写的是 `autonomy.perception --conf=…`，但 CMake 没有这个
二进制，只有回放、桩与房间分割工具，主链路走 `perception.dag`。跑不通先核这一项。

## 改一处重编

域之间单向依赖，`CMakeLists.txt` 的 `DEPENDENCIES` 是唯一声明处，代码里不允许顺手 include。
每域都直接链 `common` 与生成的 `autonomy_proto`，下表省掉这两条恒定的边。

| 域 | 依赖 | 改了连带重编 |
|---|---|---|
| `transform` | 无 | `map`、`localization`、`planning`、`control`、`task` |
| `map` | `transform` | `planning`、`control`、`task` |
| `localization` | `transform` | 只有链它的可执行文件 |
| `planning` | `map`、`transform` | `task`、`system`、`bridge` |
| `control` | `map`、`transform` | `task`、`sensor`、`system`、`bridge` |
| `task` | `planning`、`control`、`map` | `system`、`bridge` 与最终二进制 |
| `sensor` | `control` | 只有桩与工具 |
| `system` | `task` | `bridge` |
| `bridge` | `system` | 桥接进程本身 |
| `vehicle`、`perception`、`prediction`、`audio` | 无，只链基础层 | 自己与加载它的进程 |

改 `common` 或改 proto 是全量重编，这是唯一要留预处理时间的一类；其余按第三列往下数。

构建开关分两层，一层在根 `CMakeLists.txt`，一层按域自动生成：

| 开关 | 作用 | 默认 |
|---|---|---|
| `BUILD_GRPC` | gRPC 与桥接进程 | ON |
| `BUILD_AUTOVIZ` | 可视化 | ON |
| `BUILD_TOOLS` | 工具目标 | ON |
| `BUILD_TEST` | 单元测试 | OFF |
| `BUILD_DOCS` | Sphinx 文档 | OFF |
| `BUILD_PROMETHEUS` | 指标上报 | OFF |
| `AUTONOMY_BUILD_<DOMAIN>` | 单个域，由 `autonomy_modules()` 生成 | 全 ON |

前六个是根 `CMakeLists.txt` 的 `option()`，最后一个是遍历 `autonomy/*/CMakeLists.txt` 自动
生成的。前缀写错（如 `BUILD_PLANNING`）不报错，只进 CMake 的「未使用的变量」。

`package.xml` 与 CMake 缓存是两层，别混：

| 参数 | 说明 |
|---|---|
| `build_depend` | 四项硬依赖：Eigen3、glog、Threads、Ceres |
| `AUTONOMY_BUILD_MODULES` | 默认空，分号分隔指定只编哪几个模块 |

`build_depend` 漏写，上游包在干净环境编不过；模块名写错，该域被静默跳过，构建成功却没产物。
其余依赖由各域 `autocmake_find` 探测，不写进 `package.xml`。

不知道某个功能在哪个域、有没有进构建，用这三条命令：

```bash
ls autonomy/                                                          # 功能属于哪个域
cmake -S . -B build/check -GNinja 2>&1 | grep -i 'autonomy domains'    # 哪些域进了构建
grep -rn 'autocmake_binary(autonomy\.' autonomy/*/CMakeLists.txt       # 二进制从哪来
```

新加目录没进构建：放 `autonomy/` 下并补 `CMakeLists.txt`，`autonomy_modules()` 用 GLOB 收集。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|:------------------|:----------------|:-------------|:-------------|
| `controller_frequency` | double，20 Hz（`controller.pb.txt`） | 决策层控制周期 | 与 `model_dt` 不匹配即节拍错位 |
| `model_dt` | double，0.05 s | 预测步长 | 与上面不是倒数，时间轴失真 |
| `default_planner_id` | string；任务层 `far_planner`，服务 `navfn_planner` | 全局规划器 | 两层各一个值，改一处不同步 |
| `goal_reached_tolerance` | double，0.20 m（不生效） | 应用层到点判定 | 生效的是控制器 `xy_goal_tolerance` |
| `bt_loop_duration` | int，10 ms（不生效） | 行为树 tick 周期 | 周期由 `BtDefaults` 按树写死 |
