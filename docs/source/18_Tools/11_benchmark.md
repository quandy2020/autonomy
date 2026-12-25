# 实验与评测平台（benchmark）

默认行为：`benchmark` 是独立安装的 Python CLI，配置驱动。一次 `benchmark run` 按 YAML 创建任务
模式、规划器与仿真后端，跑完 episode 后由评测器汇总四组指标，结果落在 `data/eval_results/`。

本页范围：六类任务、九种模式、七个仿真后端、注册的规划器与评测口径、CLI 与产物。它与 autosim 的
关系见[仿真概览](../12_Simulation/01_overview.md)，通信走 autolink，见[通信架构](../03_Communication/01_architecture.md)。

![左列三个维度汇入 episode，右侧四组指标；底部是产物位置](images/fig_benchmark_grid.png)

## 六类任务

| 任务 | 评什么 | 输入 |
|---|---|---|
| `navigate` | 目标、航点、探索 episode | 仿真器与规划器 |
| `slam` | ATE / RPE / 地图覆盖率 | 里程计或 `/odom` 与真值 |
| `perception` | 激光聚类查准率与查全率 | 障碍真值 |
| `collect` | 示范数据导出 | JSONL，可选 LeRobot |
| `replay` | 离线回放到 `/cmd_vel` | 录制数据 |
| `hil` | 硬件在环，带安全钳位与孪生体 | 真机与仿真孪生 |

## 九种任务模式

| 模式 | 行为 |
|---|---|
| `scenario` | 读固定场景，起点、终点、密度都由文件给定 |
| `random` | 随机采样起终点与障碍数量 |
| `parametrized` | 按难度课程逐级加难 |
| `guided` | 给航点序列，按序通过 |
| `explore` | 以覆盖率为目标 |
| `zones` | 在具名矩形区域内采样起点、终点与障碍 |
| `staged` | 按难度课程分阶段推进，默认三档 |
| `dynamic` | 动态障碍与移动行人 |
| `benchmark` | 多个阶段串成一套对照实验 |

`docs/tasks.md` 只列了前五种，代码里注册的是九种（`tasks/modes/*.py` 的 `name`）。以代码为准，
读文档时先对一下版本。

## 七个仿真后端

| 后端 | 类型 | 说明 |
|---|---|---|
| `flatland` | 轻量二维 | 无外部依赖，适合回归 |
| `fake` | 理想化 | 只验证接口与流程 |
| `gazebo` | 三维物理 | 需要 Gazebo 运行时 |
| `unity` | 三维渲染 | 需要 Unity 构建产物 |
| `habitat` | 室内三维 | 与 autosim 的 Habitat 后端同源 |
| `isaac` | 高保真 | 需要 Isaac 环境与资产 |
| `hil` | 硬件在环 | 真机指令经安全钳位送孪生体 |

后端按名字注册。名字写错时启动即报未知后端，不会静默回落到 `flatland`。

## 规划器

注册表里有十个名字：`dwa`、`teb`、`mpc`、`mppi`、`nmpc`、`pure_pursuit`、`policy`、`hybrid`、
`switching`、`autonomy_mppi`。前三类对应经典局部规划、优化与学习策略；`hybrid` 与 `switching`
按条件在多个规划器之间切换；`autonomy_mppi` 直接对接本栈的 MPPI 实现。

社交避障的一批 DRL 名字（`cadrl`、`crowdnav` 等）由 `arena_rl` 映射到 `policy` 后端，
所以配置里能写这些名字，但注册表里没有独立实现。

## 四组指标

| 指标 | 看什么 |
|---|---|
| safety | 碰撞、最小间距、越界 |
| efficiency | 路径长度、耗时、成功率 |
| smoothness | 加加速度、转向变化 |
| social | 私人空间、朝向、被看见比例 |

四组由 `ArenaEvaluation.summarize()` 一次算出，输出 JSON、Markdown 与 HTML 三种形式。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["YAML：task.mode + planner + sim"] --> B["create_mode() + make_planner() + create_simulator()"]
  B --> C["run_episode()：轨迹点"]
  C --> D["ArenaEvaluation.summarize()"]
  D --> E["data/eval_results/"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D process
  class A,C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

episode 是评测的最小单位：一次运行、一条轨迹、一份指标。多样本比较时看分布而不是单条结果，
否则一次幸运的通过会被当成算法变好。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `task.mode` | 字符串，由 `--mode` 给 | 选任务模式 | 写成未注册的模式时启动即报错 |
| `task.episodes` | 整数，1 | 每组跑多少 episode | 太少时指标抖动大，结论不可用 |
| `task.map` | 字符串，取自预设 | 选地图 | 与后端不匹配时报缺场景 |
| `task.scenario` | 路径，空 | 指定场景文件 | 路径错时启动失败 |
| `planner.name` | 字符串，取自预设 | 选规划器 | 不在注册表时启动报未知规划器 |
| `humans.name` | 字符串，空 | 选行人模型 | 未标注场景算不出社交指标 |

`--set` 可重复，后写的覆盖先写的。改一组参数跑两次，是这套平台最常用的对照方式。

## 使用指南

```bash
cd src/autonomy/benchmark
pip install -e ".[dev]"
benchmark list
benchmark doctor
bash scripts/smoke_e2e.sh
benchmark run --mode benchmark --set task.episodes=8
benchmark eval --episodes 5 --set humans.name=hunav --set planner.name=cadrl
benchmark dashboard
```

`doctor` 先查环境与依赖，`list` 列出可用的模式、规划器与后端；两者都通过再跑实验，能省掉大量
「跑到一半才发现缺资产」的时间。`smoke_e2e.sh` 是最小闭环，新机器先跑它。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动报未知后端 | 后端名拼错或未安装 | 用 `benchmark list` 核对 |
| 报未知规划器 | 名字不在注册表 | 换注册名，DRL 名字走 `arena_rl` |
| 三维后端起不来 | 缺 Gazebo / Unity / Isaac 运行时 | 先用 `flatland` 验证流程 |
| 评测结果为空 | episode 没跑出轨迹 | 查 `run` 阶段的日志 |
| 指标抖动大 | episode 数太少 | 增加 `task.episodes` |

## 边界

三维后端依赖各自运行时与资产，环境缺失时表现为启动失败而不是降级；社交指标依赖行人模型与
场景标注，未标注的场景算不出可比数值。跨后端比较前先确认同一套指标口径与同一批 episode。

## 小结

评测平台把「仿真器 × 规划器 × 任务模式 × 指标」四件事解耦，靠配置文件组合。跑实验的顺序是
`doctor` → `smoke_e2e.sh` → 小样本 `run` → 加 episode 数 → 比较分布。九种模式与七个后端
以代码注册表为准。

## 延伸阅读

- 仿真后端与场景：[仿真概览](../12_Simulation/01_overview.md)
- 数据采集与回放：[数据闭环（autoloop）](10_autoloop.md)
- 周边包依赖：[周边包入口](09_ecosystem.md)

章末向下：[常见问题指南](../19_FAQs/00_guide.md)。
