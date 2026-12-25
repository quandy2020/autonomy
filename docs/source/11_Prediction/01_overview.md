# 预测概览

预测的输入是目标的历史轨迹，输出是未来若干秒的位姿序列。它位于跟踪之后、规划之前，
属于「让规划提前一步」的那一环。

## 数据流：在系统中的位置

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  P["感知"] --> T["跟踪"] --> D["预测"] --> PL["规划"] --> C["控制"]
  T --> ID["目标身份与历史"]
  D --> TR["动态障碍轨迹"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class ID entry
  class P,T,D,PL,C process
  class TR data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

没有跟踪就没有稳定输入；没有预测，规划只能把动态障碍当成静止障碍处理。

## 输出形态

| 形态 | 内容 | 消费方 |
|---|---|---|
| 轨迹 | 带时间戳的位姿序列 | 规划、控制 |
| 概率分布 | 多模态轨迹与权重 | 决策 |
| 占据预测 | 未来时刻的占据栅格 | 局部规划 |

第一种最简单，第三种最贴近规划的需要。当前版本面向第一种设计接口。

![预测域的实际完成度与可用替代](images/fig_prediction_status.png)

左边的八行是逐个文件核对的结果，右边是同一份代码里唯一能直接调用的部分：公共库的三个
运动模型。看这张图只需要一个结论——不要按「预测已经能用」来排计划。

## 当前实现范围

| 组件 | 状态 | 说明 |
|---|---|---|
| 虚接口 | 已定义 | 仅析构函数，作为扩展点 |
| 服务器 | 只有声明 | 构造与析构未定义，实例化会在链接期失败 |
| 组件 | 空文件 | `prediction_component.cpp` 与 `.hpp` 都是 0 行 |
| 进程 | 无 | 没有 `main.cpp`，也没有 `add_executable` |
| 配置 | 空结构 | 尚无参数 |
| 流水线 | 目录就位 | 仅说明文档 |
| 运动模型 | 可用 | 位于公共工具库 |

这张表是本章最重要的一页内容：它决定读者是否应该把时间投入到预测模块。

## 可用替代

在完整预测接入之前，动态障碍的处理依赖两条已有能力：

| 能力 | 来源 | 效果 |
|---|---|---|
| 即时障碍标记 | 代价地图障碍层 | 看到即避让 |
| 膨胀代价 | 代价地图膨胀层 | 留出安全余量 |

两者都是「反应式」，不是「预判式」。在低速场景足够，在高速或人机混行场景不足。

## 运动模型为什么单列

因为它是当前唯一可复用的实质能力：`KalmanFilter` 用它做状态转移，将来的预测器可以直接
拿它做外推。注意控制器**不**用它——MPPI 有自己的一套 `motion_models.hpp`。

| 使用方 | 用途 |
|---|---|
| `KalmanFilter` | 状态转移矩阵与预测步 |
| 预测器（待接入） | 目标轨迹外推 |

## 小结

预测位于跟踪与规划之间，输出未来轨迹。当前版本的实质能力是运动模型，流水线尚未接通，
动态障碍处理仍以反应式为主。

## 延伸阅读

- 三种模型：[运动模型](06_motion_models.md)
- 扩展点：[架构](05_architecture.md)
- 反应式替代： [感知章节的障碍感知](../10_Perception/08_obstacle_perception.md)

接下来读：[快速开始](02_quickstart.md)。
