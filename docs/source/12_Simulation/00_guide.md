# 仿真指南

仿真的价值不是「好看」，而是**让同一份代码在没有机器人的情况下跑起来，并且行为与真机
同构**：同样的通道、同样的坐标系、同样的控制频率。做到这三点，仿真里验证过的配置才能
上车。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 该选哪个后端 | 本章「五个后端」与「什么时候用哪个」 |
| 仿真里跑通了，真机为什么不行 | 本章「三个一致性」 |
| 想先跑起一个最轻的场景 | [快速开始](02_quickstart.md) |
| 传感器噪声、遮挡、时间推进怎么建模 | [仿真中的数学](03_math.md) |
| 改配置、换场景、换机器人、看命令行 | [使用指南](04_usage.md) |
| 后端协议、能力开关、桥接通道 | [仿真架构](05_architecture.md) |
| 看 autosim 自己的结构与脚本 | [autosim](06_autosim.md) |
| 要接 Gazebo Sim 或 MuJoCo 场景 | [Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md) |
| 舞台、机器人与传感器挂点怎么配 | [车辆抽象与舞台](08_vehicle_stage.md) |
| 五个后端的能力与代价对照 | [仿真综述](09_survey.md) |

仿真的验收标准不是「画面像」，而是**同一份配置在仿真与真机上表现一致**。三条一致性（通道名、
坐标系、控制频率）缺一条，仿真里调好的参数上车就会失效。

## 五个后端

| 后端 | 配置 | 场景与引擎 | 特点 |
|---|---|---|---|
| `fake` | `config/fake.yaml` | 程序化世界，无渲染 | 差速模型加场景地图，秒级起停 |
| `habitat` | `config/habitat.yaml` | HM3D / MP3D / GLB，Habitat-Sim | 照片级室内场景，默认后端 |
| `isaac` | `config/isaac.yaml` | USD 场景，IsaacLab / Kit | 刚体物理与接触，支持 HuNav 行人 |
| `mujoco` | `config/mujoco.yaml` | MJCF 场景，MuJoCo | `mj_ray` 激光、离屏 RGB-D、URDF 关节运动学 |
| `gzsim` | `config/gzsim.yaml` | SDF 场景，Gazebo Sim | 无头 server，盒射线传感 |

`--backend` 与 `--list` 都接受这五个名字。`backends/` 下另有一个未注册的 `holoocean ` 目录
（目录名带尾随空格），它不在 `BACKENDS` 与注册表里，不要当可用后端。

## 三个一致性

| 一致性 | 含义 | 违反后果 |
|---|---|---|
| 通道 | 与真机同名同类型 | 上层代码要改 |
| 坐标系 | 与真机同样的变换链 | 位姿与地图错位 |
| 时间 | 控制频率与看门狗一致 | 控制抖动或误判断线 |

第三条最容易忽略：默认控制频率 50 Hz、看门狗 0.5 秒，仿真若跑不到该频率，看门狗会
误判通信中断。

## 什么时候用哪个

按验证目标与已有资产逐项判断：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1(["只验证流水线？"]) -->|是| A1["fake"]
  Q1 -->|否| Q2(["要照片级室内场景？"])
  Q2 -->|是| A2["habitat"]
  Q2 -->|否| Q3(["要刚体物理 / USD？"])
  Q3 -->|是| A3["isaac"]
  Q3 -->|否| Q4(["有 MJCF 或关节臂？"])
  Q4 -->|是| A4["mujoco"]
  Q4 -->|否| Q5(["有 Gazebo SDF 世界？"])
  Q5 -->|是| A5["gzsim"]
  Q5 -->|否| A6["fake（起点）"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A6 entry
  class A1 data
  class Q1,Q2,Q3,Q4,Q5 decision
  class A2,A3,A4,A5 external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

没有必须渲染或复用的资产时，从 `fake` 起步最省时间；需要真实户型选 `habitat`，需要接触与
PhysX 选 `isaac`，已有 MJCF 或 SDF 世界就分别选 `mujoco` 与 `gzsim`。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["概览"] --> B["快速开始"]
  B --> C["autosim"]
  C --> D["架构"]
  C --> E["Gazebo Sim 与 MuJoCo 后端"]
  C --> F["车辆抽象与舞台"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class D,F data
  class C,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先看概览理清五个后端与两种模式，再用快速开始跑通 `fake`，然后按需要读 autosim 的内部
结构与外部引擎页面。参数和配置细节集中在使用指南，按需查阅即可。

## 常见误区

**误区一：以为仿真跑通就能上车。**
能上车的是「配置与契约」，不是「参数」。仿真里的摩擦、延迟、噪声与真机不同，参数仍需
现场标定。

**误区二：以为仿真越真实越好。**
照片级渲染消耗算力。流水线联调时，假仿真的迭代速度是它的数十倍。

**误区三：以为仿真可以跳过坐标系。**
仿真最容易「看起来对」的原因是视角固定。切换到真机后，坐标系错误立刻显现。

**误区四：以为多后端要写多份代码。**
后端只负责产生传感器数据与接收速度指令，上层不感知后端。需要改代码说明抽象没做对。

**误区五：以为每个后端都能跑关节机器人。**
`isaac` 只接受带 `usd_robot` 的两台轮式底盘；关节控制只有 `habitat` 与 `mujoco` 支持，
`fake` 与 `gzsim` 只驱动 kinematic 底盘。

## 自检清单

- [ ] 能说出五个后端各自适用场景与启动依赖
- [ ] 知道控制频率与看门狗的关系
- [ ] 知道仿真与真机必须共享哪三样东西
- [ ] 能判断「仿真通过」能证明什么、不能证明什么
- [ ] 知道切换后端只需改配置或命令行，不用改上层代码

## 小结

仿真用「同构」换取「可验证」：通道、坐标系、时间三者一致，仿真结论才有迁移价值。后端
选择看验证目标与已有资产，不看渲染效果；默认从 `fake` 起步，再按需换到场景或物理后端。

## 延伸阅读

- 后端全貌：[概览](01_overview.md)
- 最快跑通：[快速开始](02_quickstart.md)
- autosim 内部结构：[autosim](06_autosim.md)
- 外部引擎：[Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md)
- 下一章：[Visualization 可视化指南](../13_Visualization/00_guide.md)
