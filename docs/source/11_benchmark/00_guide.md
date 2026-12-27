# Benchmark 指南

`benchmark` 提供可复现的评测：固定场景与固定任务，跑完给出指标，用来判断一次改动是变好还是变坏。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 有哪些任务模式、选哪个 | [任务模式](02_modes.md) |
| 怎么起一次评测、结果怎么看 | [评测入口](01_benchmark.md) |
| 指标怎么横向对比 | [任务模式](02_modes.md) 的「结果口径」一节 |
| 场景怎么加、任务怎么扩 | [评测入口](01_benchmark.md) 的「扩展」一节 |
| 六种任务与仿真器怎么配 | [任务与仿真器](03_tasks.md) |
| 挂了但不知道是场景问题还是算法问题 | 本页「判定顺序」一节 |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["选任务模式"] --> B["起评测"]
  B --> C["读指标"]
  C --> D{"是否回归"}
  D -->|是| E["定位到域"]
  D -->|否| F["留档基线"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C process
  class D decision
  class E data
  class F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

评测本身不产出算法，它只回答一个问题：这次改动让指标变好还是变坏。读之前先有基线，否则数字没有意义。

## 判定顺序

一次评测失败，按下面的顺序排除，不要跳步：

| 顺序 | 排除项 | 判据 |
|---|---|---|
| 1 | 场景本身不可行 | 换 `scenario` 模式单跑同一场景 |
| 2 | 模式用错 | 检查命令行是否显式写了模式 |
| 3 | 随机波动 | 同配置跑三次，看方差 |
| 4 | 真回归 | 以上都排除后才归到算法域 |

前三步都过了，才有资格说「这是回归」。直接跳到第四步，会把场景缺陷当成算法退化。

## 与其他章的关系

| 相邻章 | 边界 |
|---|---|
| [03_autonomy](../03_autonomy/00_guide.md) | 评测调用算法域，但不改它的实现 |
| [07_autosim](../07_autosim/00_guide.md) | 仿真提供物理与传感器，评测提供任务与指标 |
| [10_autoloop](../10_autoloop/00_guide.md) | 那里收现场数据，这里收场景与分数 |
