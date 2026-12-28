# 仿真指南

`autosim` 用同一套通道、坐标系和控制频率，在没有真机时跑通上层代码。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看五个后端怎么接到同一条桥 | [仿真概览](01_overview.md) |
| 先用 `fake` 跑通 | [快速开始](02_quickstart.md) |
| 噪声、遮挡、时间推进 | [仿真中的数学](03_math.md) |
| 改配置、换场景、换机器人 | [使用指南](04_usage.md) |
| 后端协议与桥接通道 | [仿真架构](05_architecture.md) |
| 看 autosim 目录与脚本 | [autosim](06_autosim.md) |
| 接 Gazebo Sim 或 MuJoCo | [Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md) |
| 配舞台、机器人、传感器挂点 | [车辆抽象与舞台](08_vehicle_stage.md) |
| 对照五个后端的能力 | [仿真综述](09_survey.md) |
| 采 LeRobot 数据 | [数据采集与 LeRobot](10_dataset.md) |

验收看三条：通道名、坐标系、控制频率。缺一条，仿真里调好的参数上车会失效。

## 五个后端

| 后端 | 配置 | 适用 |
|---|---|---|
| `fake` | `config/fake.yaml` | 流水线联调，秒级起停 |
| `habitat` | `config/habitat.yaml` | 照片级室内场景 |
| `isaac` | `config/isaac.yaml` | 刚体物理与接触 |
| `mujoco` | `config/mujoco.yaml` | MJCF 与关节臂 |
| `gzsim` | `config/gzsim.yaml` | Gazebo SDF 世界 |

`--backend` 与 `--list` 只接受这五个名字。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["仿真概览"] --> B["快速开始"]
  B --> C["使用指南"]
  C --> D["仿真架构"]
  C --> E["Gazebo Sim 与 MuJoCo 后端"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C process
  class D,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先跑通 `fake`，再按资产换后端。默认控制频率 50 Hz，看门狗 0.5 秒。

下一章：[可视化指南](../08_autoviz/00_guide.md)。
