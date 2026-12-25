# 预测指南

预测回答一个问题：**别人接下来会往哪走。** 它把当前观测外推成未来几秒的轨迹，供规划在
动态环境里提前避让。没有预测，规划只能对「此刻在哪」反应，永远慢半拍。

本章同时承担一个说明义务：预测域在当前版本只有接口与骨架，运动模型已经可用，完整流水线
尚未接通。文档必须把这件事讲清楚，而不是留一个看似可用的入口。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 预测在系统中做什么、输出什么 | [概览](01_overview.md) |
| 当前版本能跑什么、不能跑什么 | [概览](01_overview.md)、[快速开始](02_quickstart.md) |
| 运动模型有哪些、怎么选 | [运动模型](06_motion_models.md) |
| 要接入自己的预测器，接口在哪 | [架构](05_architecture.md) |
| 预测结果怎么被规划使用 | [使用指南](04_usage.md) |
| 外推公式与误差增长怎么算 | [数学原理](03_math.md) |
| 与文献方法的对照 | [预测综述](07_survey.md) |

## 三个概念

| 概念 | 含义 | 与预测的关系 |
|---|---|---|
| 跟踪 | 把检测串成同一目标的轨迹 | 预测的输入 |
| 运动模型 | 描述目标如何运动 | 预测的假设 |
| 评估 | 衡量预测好坏 | 预测的验收 |

三者构成一条链：跟踪给历史，模型给外推，评估给反馈。

## 现状与边界

| 能力 | 状态 |
|---|---|
| 预测接口 | 已定义（虚接口，仅析构函数） |
| 预测库 `autonomy_prediction` | 默认参与构建并编过，只含接口与服务器声明 |
| `PredictionServer` | 构造与析构未定义，实例化会在链接期失败 |
| 预测组件 | `prediction_component.*` 三个文件均为 0 行，不注册组件 |
| 运动模型 | 已实现三种（线性、差速、静止），在 `autonomy/common/motion_model/` |
| 预测流水线 | 目录与说明就位，实现待接入 |
| 评估器 | 同上 |

这张表比任何承诺都重要：读者据此判断「能不能拿它做验收」。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["概览"] --> B["运动模型"]
  B --> C["架构"]
  C --> D["使用指南"]
  D --> E["综述"]
  B --> F["数学原理（外推与误差）"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先读运动模型，因为它是当前唯一可用的实质内容；架构页说明接口在哪里扩展。

## 常见误区

**误区一：以为预测等于跟踪。**
跟踪回答「它现在在哪、刚才在哪」，预测回答「它接下来在哪」。前者是后者的输入。

**误区二：以为预测越远越好。**
外推越长，误差越大。三到五秒是常见上限，超过后预测值不比「保持当前速度」更可信。

**误区三：以为线性模型就是匀速。**
`LinearMotionModel` 是常加速度分块转移矩阵，`predict` 直接算 $\Phi\mathbf{x}$；真正「速度不变」
的是差速模型的直线分支。两者状态量也不同，不能互换。

**误区四：以为没有预测就不能避障。**
代价地图的膨胀与动态障碍的即时标记已经能提供基础保护。预测是提升，不是前提。

## 自检清单

- [ ] 能说清跟踪与预测的分工
- [ ] 知道当前版本哪些能力可用、哪些不可用
- [ ] 知道三种运动模型各自的假设
- [ ] 知道预测时间越长误差越大
- [ ] 知道接入自定义预测器的位置

## 小结

预测的价值是把「反应」变成「预判」。本章的写法是「先讲清能力边界，再讲方法」：能用的
部分（运动模型）讲透，未接通的部分（流水线）说明接口与状态。

## 延伸阅读

- 能力边界：[概览](01_overview.md)
- 三种模型：[运动模型](06_motion_models.md)
- 扩展点：[架构](05_architecture.md)
- 下一章：[Simulation 仿真](../12_Simulation/00_guide.md)
