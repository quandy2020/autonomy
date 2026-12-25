# 控制指南

控制把「一条路径」变成「每 50 毫秒一组轮速」。它是整机里唯一直接驱动执行器的域，因此
所有上游误差最终都在这里显形：位姿抖动、路径不连续、代价地图滞后，都会表现为车身抖动
或跟随偏差。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 该用哪个控制器 | 本章「七个控制器」与「选型判断」两节 |
| 配了控制器却没生效 | [控制架构](01_architecture.md) 的加载与选择 |
| 到点不停、提前停、停歪 | [检查器](02_checkers.md) |
| 起步顿挫、速度跳变 | [速度平滑器](03_velocity_smoother.md) |
| 想对比七个实现的参数 | [控制器总览](04_controller_algorithms.md) |
| 四类检查器逐个的判据与参数 | [检查器专题](checker/index.rst) |
| 上游控制器对接探索时怎么组装 | [探索原生控制输入](controller/09_native_exploration_io.md) |
| 七个控制器各自的实现细节 | [控制器专题](controller/index.rst) |
| 机械臂怎么规划与执行 | [机械臂操作栈](05_manipulation.md) |
| 要看与 Nav2 控制器的差异 | [控制综述](06_survey.md) |

三个量决定行为形态：控制频率（缺省 20 Hz）、失效容忍拍数（30）、是否发布零速。改任何一个，都要
同时检查控制器里的 `model_dt` 与检查器的时限，否则会出现「配置对但行为不对」。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["控制架构"] --> B["控制器总览"]
  B --> C["控制器专题（按选型结果）"]
  A --> D["检查器"]
  B --> E["速度平滑器（已实现，未接入）"]
  D --> E

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先读架构页的每拍六步，再按场景在总览页选控制器。检查器与控制器独立，调错会盖掉控制器本身的
表现；平滑器目前不在链路里，读它是为了判断要不要接、以及接在哪里。

## 控制的四个部件

| 部件 | 作用 | 失败表现 |
|---|---|---|
| 控制器 | 按路径生成速度 | 不跟随或跟随超调 |
| 目标检查器 | 判断是否到达 | 到点不停或提前停 |
| 进度检查器 | 判断是否卡住 | 顶墙不报错 |
| 速度平滑器 | 限加速度与限速（未接入） | 配了参数也不改变行为 |

实际链路是「控制器出速度 → 检查器决定何时结束」，平滑器不在其中。要限变化率得自己接，
接入点与风险见[速度平滑器](03_velocity_smoother.md)。

上表四行对应的页面：[控制器总览](04_controller_algorithms.md)与[控制器专题](controller/index.rst)、
[检查器](02_checkers.md)与[检查器专题](checker/index.rst)、[平滑器实现](smoother/index.rst)。

![二十三页的四组与三件先对齐的事](images/fig_control_map.png)

左边四列是本章的页面分布，底部三行是最容易踩的三处：配置里挂载五个控制器、工厂里认出
七类、检查器只接了两个 Simple。看这张图能直接回答「我改的配置到底生不生效」。最右一列只有一页：平滑器是算法与接线现状，
当前没有接进控制链路。

## 七个控制器，默认挂载五个

| 控制器 | 方法 | 特点 |
|---|---|---|
| Graceful | 几何跟踪 | 转向平顺，参数少 |
| MPPI | 采样与最优控制 | 通用性强，算力需求高 |
| NMPC | 非线性模型预测 | 约束表达明确 |
| RPP | 纯跟踪 + 速度调节 | 直道好调，弯道依赖前视距离 |
| Sando | 动态环境避障 | 面向移动障碍 |
| Policy | 学习策略驱动 | 需要训练产物 |
| NeuPAN | 神经规划与控制一体 | 可选，需模型文件 |

`conf/controller.pb.txt` 默认挂载 5 个：`graceful_controller`、`mppi_controller`、
`nmpc_controller`、`sando_controller`、`policy_controller`；`neupan_controller` 那一行被注释掉。
RPP 的类名在工厂里认（`RegulatedPurePursuitController`），但配置里没有对应行，要用得自己加。

## 选型判断

按算力、场景与模型条件逐项判断：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1(["算力受限（板端单核）？"]) -->|是| A1["Graceful"]
  Q1 -->|否| Q2(["需要处理动态障碍？"])
  Q2 -->|是| A2["Sando"]
  Q2 -->|否| Q3(["需要显式约束（速度、加速度）？"])
  Q3 -->|是| A3["NMPC"]
  Q3 -->|否| Q4(["有训练好的策略？"])
  Q4 -->|是| A4["Policy"]
  Q4 -->|否| A5["MPPI（默认通用）"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A1,A2,A3,A4,A5 data
  class Q1,Q2,Q3,Q4 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 三个关键量

| 量 | 默认 | 含义 |
|---|---|---|
| 控制频率 | 20 Hz | 每 50 毫秒一拍 |
| 失效容忍 | 30 拍 | 连续失败约 1.5 秒后放弃 |
| 零速发布 | 开启 | 停止时显式发布零速 |

第一个量决定控制周期预算；第二个决定「卡住多久算失败」；第三个决定停车时执行器是否
收到明确指令，而不是靠超时。

## 常见误区

**误区一：以为控制频率越高越好。**
频率提高会压缩每拍预算。20 Hz 对应 50 毫秒，其中要完成位姿查询、代价查询与优化求解。

**误区二：以为控制器能弥补坏路径。**
路径含尖角时，任何控制器都会抖动。先修路径曲率，再调控制器。

**误区三：以为到点判定只看距离。**
只判距离会在高速时冲过目标。位置、朝向、停止状态三者需要组合判定。

**误区四：以为平滑器只是限速。**
它同时限制加速度与转向变化率，是消除顿挫的主要手段。

## 自检清单

- [ ] 能说出四个部件的分工
- [ ] 知道控制频率与每拍预算的关系
- [ ] 知道失效容忍拍数对应多长实际时间
- [ ] 能区分「到点不停」与「卡住不报」
- [ ] 知道平滑器限制的是变化率而非绝对值

## 小结

控制由控制器、两类检查器与平滑器组成。三个关键量（频率、容忍、零速）决定安全边界，
四个步骤（选控制器、调检查器、开平滑、验闭环）决定调试路径。

## 延伸阅读

- 数据流：[架构](01_architecture.md)
- 控制器对照：[控制器总览](04_controller_algorithms.md)
- 到点判定：[检查器](02_checkers.md)
- 下一章：[Perception 感知](../10_Perception/00_guide.md)
