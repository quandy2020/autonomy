# 仿真概览

`autosim` 是多后端的**传感器–执行器桥**：把仿真世界里的传感数据发到 autolink，订阅 `/cmd_vel`
推进机器人，并同步 TF 与时钟。它不实现定位、导航与地图 RPC——这些仍由 `autonomy` 负责。

![五个后端与同一条桥](images/fig_autosim_bridge.png)

上半部分是唯一的回路：传感出、指令进。下半部分五张卡片是五个后端的真实能力位，取自
`autosim/autosim/backends/capabilities.py`；后端只声明能力，调用方不按后端名字分支。

## 问题与适用场景

仿真解决的是「没有机器人也能验证整条链路」的问题：同一套通道名、坐标系与控制频率，让配置在
仿真与真机之间直接迁移。它适合回归、算法联调与场景压测，不替代真机上的噪声与延迟验证。

| 你想验证的事 | 优先选择 | 理由 |
|---|---|---|
| 通道名、坐标系、控制闭环 | `fake` | 无渲染依赖，秒级起停 |
| 真实户型与照片级传感 | `habitat` | HM3D / MP3D / GLB 场景与渲染 |
| 接触、摩擦、USD 资产 | `isaac` | Kit + PhysX 刚体物理 |
| MJCF 模型、关节臂、离屏 RGB-D | `mujoco` | `mj_ray` 与 `mujoco.Renderer` |
| 已有 Gazebo SDF 世界 | `gzsim` | 内置无头 Gazebo Sim server |

## 五个后端

| 后端 | 场景来源 | 特点 | 启动依赖 |
|---|---|---|---|
| `habitat`（默认） | HM3D 场景名、`empty`、`.glb` 路径 | 渲染质量高，导航网格约束 | Habitat-Sim |
| `fake` | 程序化世界，无渲染 | 秒级起停，适合流水线回归 | 无 |
| `isaac` | IsaacLab 的 USD 资产 | 刚体物理与接触 | `ISAACLAB_PATH` |
| `mujoco` | `scenario` 编译成 MJCF 墙盒，或 `.xml` 路径 | `mj_ray` 激光、离屏 RGB-D、关节运动学 | `mujoco>=3.1` |
| `gzsim` | `scenario` 编译成 SDF 墙盒，或 `.sdf` / `.world` 路径 | 无头 `ign gazebo` server，盒射线传感 | Gazebo Sim（`ign gazebo`） |

`--backend` 的合法值就是这五个；它们都在 `backends/registry.py` 注册，可用 `--list` 核对。

## 两种模式

| 模式 | 谁管 `map→odom` | 额外输出 | 用途 |
|---|---|---|---|
| `slam`（默认） | 定位模块 | 无 | 验证定位与建图 |
| `nav` | 仿真直接给真值 | 真值 `/map` | 只想验证规划与控制 |

`nav` 模式把定位从链路上摘掉：地图与位姿都是真值，规划器的失败一定来自规划或控制，不是定位
漂移。这是排查导航问题最省时间的一种跑法。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  W["仿真世界"] -->|渲染 / 物理| S["传感器帧"]
  S --> CH["Autolink 通道"]
  CH --> P["定位 / 感知 / 规划"]
  P --> C["控制"]
  C -->|/cmd_vel| W
  W -->|同步发布 TF 与时钟| T["TF 与时钟"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class P,C process
  class S,T data
  class W,CH external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方向 | 内容 | 说明 |
|---|---|---|
| 出 | 激光、图像、深度、IMU、里程计 | 通道名与真机一致，下游不区分来源 |
| 进 | `/cmd_vel` | 唯一执行入口，差速或关节按机型 |
| 出 | TF 与时钟 | `slam` 模式由定位持有 `map→odom` |

桥只做传感器与执行器，不实现定位、导航或地图 RPC；这些仍由 `autonomy` 各域负责。

## 与真机的差异

| 项 | 仿真 | 真机 |
|---|---|---|
| 传感器噪声 | 可配置，通常更干净 | 真实噪声与遮挡 |
| 延迟 | 固定且已知 | 波动且难测 |
| 场景 | 静态或脚本化 | 动态且不可控 |

第一项的差异会让算法在仿真里「太顺」：噪声下的鲁棒性必须在真机验证。

## 失效条件

| 条件 | 现象 |
|---|---|
| 机器上已有实例 | 第二个实例被锁挡住，日志提示锁路径 |
| `ISAACLAB_PATH` 未设置 | `isaac` 后端导入失败 |
| 未安装 `mujoco` 包 | `mujoco` 后端启动时报缺依赖，按提示安装 `autosim[mujoco]` |
| 未安装 Gazebo Sim | `gzsim` 启动时报 `ign gazebo` 不在 PATH |
| `-p 1` 但未下载行人资产 | 启动时缺资产，按提示先跑下载脚本 |
| 场景名拼错 | 后端加载失败，`--list` 可查可用场景 |

## 小结

`autosim` 只做翻译，因此五个后端可以共享同一套上层；`nav` 模式移除定位变量，`slam` 模式
保留完整链路。选后端的标准是「要不要渲染、物理与已有资产」，不是「哪个更真」。

## 延伸阅读

- 命令行与配置：[使用指南](04_usage.md)
- 架构与能力开关：[仿真架构](05_architecture.md)
- 车辆与后端支持：[车辆抽象与舞台](08_vehicle_stage.md)
- 后端横向对照：[仿真综述](09_survey.md)

接下来读：[快速开始](02_quickstart.md)。
