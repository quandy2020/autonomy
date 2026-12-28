# 系统架构

一条「去 B 点」的指令从 gRPC 进入，经任务、规划、控制，变成 `/cmd_vel`。层与层之间只通过通道交换数据，不直接调用对方内部函数。

![Autonomy 分层：硬件、平台、核心能力、应用与生态](images/autonomy_architecture.png)

*看五层各自放什么。核心能力在 Autolink 之上，应用层只通过 Task API 与 Bridge 对外。*

## 分层

| 层 | 放什么 | 替换时改什么 |
|---|---|---|
| 硬件 | 底盘、激光、相机、IMU | 换设备 |
| 平台 | `autolink`、`automsgs`、`autodriver` | 换通信或驱动接口 |
| 核心能力 | 定位、地图、规划、控制、感知、预测 | 换后端或插件 |
| 应用 | 任务编排、gRPC、可视化、工具 | 换业务流程 |
| 生态 | 仿真、数据、训练、容器、部署 | 换运行环境 |

默认每个可运行域一个进程。`map`、`sensor`、`prediction` 以库形式被其他进程加载。perception 由 mainboard 加载 `perception.dag`。

## 进程

| 进程 | 职责 | 关键输出 |
|---|---|---|
| `autonomy.monitor` | 健康检查 | 健康快照 |
| `autoloop.recorder` | 录制 | `.record` |
| `autonomy.localization` | SLAM 与位姿 | `map → odom` |
| `autonomy.audio` | 语音 | 音频事件 |
| perception DAG | 检测与障碍 | 检测结果 |
| `autonomy.planning` | 全局与局部规划 | `/plan` |
| `autonomy.control` | 路径跟踪 | `/cmd_vel` |
| `autonomy.task` | 任务与行为树 | 任务状态 |
| `autonomy.bridge` | 对外 gRPC | `:5005` |

底盘驱动与仿真不在默认启动文件里，由[运行部署指南](../02_Run/00_guide.md)另行拉起。

## 导航链路

| 步 | 动作 | 产出 |
|---|---|---|
| 1 | 下发目标 | `/goal_pose` |
| 2 | `task` 拆成导航请求 | 一次导航请求 |
| 3 | `planning` 读位姿与代价地图 | 可达性结论 |
| 4 | 全局规划 | `/plan` |
| 5 | 控制器求解 | 带时戳的轨迹 |
| 6 | `control` 按 20 Hz 输出 | `/cmd_vel` |
| 7 | 驱动或仿真消费速度 | `/odom` |

主干通道：`/goal_pose` → `/plan` → `/cmd_vel` → `/odom`。`controller_frequency` 为 20 Hz，须与 MPPI 的 `model_dt: 0.05` 一致。

任务层默认规划器是 `far_planner`。直接向规划服务发请求时，默认是 `navfn_planner`。

## 仓库

| 目录 | 内容 |
|---|---|
| `autonomy/` | 业务域（15 个域目录） |
| `automsgs/` | protobuf 消息与 RPC |
| `autolink/` | IPC 运行时与命令行 |
| `autodriver/` | 底盘与传感器驱动 |
| `autosim/` | 多后端仿真 |
| `autoviz/` | 可视化 |
| `automanip/` | 机械臂与足式参考实现 |
| `autoloop/` | 数据闭环与录制 |
| `docker/` | 镜像与 `run_autonomy.py` |
| `ansible/` | 批量部署 |

域之间单向依赖。`transform` 被地图、定位、规划、控制、任务使用。改 `common` 或 proto 会牵动全量重编。域名、通道名的定义见[术语](01_glossary.md)。

下一章：[安装构建指南](../01_Build/00_guide.md)。
