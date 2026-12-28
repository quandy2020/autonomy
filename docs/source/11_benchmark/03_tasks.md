# 任务与仿真器

评测把「任务」和「仿真器」分开：任务决定判分口径，仿真器提供物理与传感器。两者在配置里各占一个键。

## 六种任务

| 任务 | 判分对象 | 主要产物 |
|---|---|---|
| `navigate` | 到点、航点、探索 | 成功率与路径长度 |
| `slam` | 定位与建图 | ATE / RPE / 覆盖率 |
| `perception` | 障碍聚类 | 精确率与召回率 |
| `collect` | 数据采集 | JSONL，可转 LeRobot |
| `replay` | 离线回放 | 灌到 `/cmd_vel` 的轨迹 |
| `hil` | 硬件在环 | 安全钳位后的对照结果 |

前三个是评分任务，后三个是数据与验证任务。选任务时先想清楚要出「分数」还是「数据」。

## 仿真器映射

| 需要的能力 | 配置项 |
|---|---|
| 2D 平面，最快 | `simulator.name=flatland` 或 `fake` |
| 3D 物理 | `simulator.name=gazebo`（sidecar + twin） |
| 场景级渲染 | `unity` 或 `habitat`（RGB-D sidecar） |
| 人形与高保真 | `isaac`（autosim + Isaac Lab） |
| 实机对照 | `hil` 加 autodriver |

sidecar 的含义是引擎跑在外部进程，评测通过 `inject_scan` 与 `sync_odom` 把扫描与里程计同步进来。
原生引擎二进制不在本仓库，这里只有适配层。

## 行人与规划器

行人模型按 `humans.name` 选：`social_force`、`pedsim`、`pysocialforce`、`orca`、`rvo2`、`hunav`、
`lightsfm`、`deep_social`、`evacuation`、`spinny`、`crowd_flow`。

规划器按 `planner.name` 选：经典 `dwa` / `teb` / `mppi` / `nmpc`，学习型 `policy` 与 ONNX 系
（`cadrl`、`crowdnav`、`rlca`、`sarl`、`applr`、`dragon`、`trail`），以及切换型 `hybrid` / `switching`。

仿真器、行人、规划器三者可自由组合，这是做消融实验的基础。换其中一个，另外两个保持不动。

## 常用命令

```bash
benchmark list
benchmark run --mode benchmark --set task.episodes=8
benchmark run --mode dynamic --set task.map=canteen
benchmark run --mode scenario --set task.scenario=configs/scenarios/demo_challenge.json
benchmark eval --set humans.name=hunav --set planner.name=cadrl --episodes 3
benchmark multi-robot --robots 2 --planner pure_pursuit
```

`benchmark list` 先确认注册了哪些仿真器、任务、规划器与模式，再决定参数。`eval` 输出安全、效率、
平滑度与状态四类指标，落在 `data/eval_results/`。

## 世界与机器人

生成世界的命令是 `benchmark generate-world`，内置迷宫、谷仓、食堂、办公室、工业五类模板，
`--prompt` 走关键词映射而非大模型。预制世界有医院、仓库、食堂、办公室四套。

机器人模型在 `configs/robots/`，覆盖 turtlebot、jackal、husky、waffle、ridgeback、tiago、dingo、
youbot、go1、cob4。换机器人只改 `robot.name`，任务与场景不变。

下一章：[常见问题指南](../12_FAQ/00_guide.md)。
