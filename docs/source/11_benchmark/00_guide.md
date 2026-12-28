# Benchmark 指南

`benchmark` 用固定场景和固定任务跑评测，回答一次改动让指标变好还是变坏。先有基线，数字才有意义。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 起一次评测、看结果落在哪 | [实验与评测平台（benchmark）](01_benchmark.md) |
| 选任务模式、对指标口径 | [任务模式](02_modes.md) |
| 配六种任务与仿真器 | [任务与仿真器](03_tasks.md) |

一次 `benchmark run` 按 YAML 创建任务模式、规划器与仿真后端，结果落在 `data/eval_results/`。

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
  class E,F data
  class D decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 判定顺序

| 顺序 | 排除项 | 判据 |
|---|---|---|
| 1 | 场景本身不可行 | 换 `scenario` 模式单跑同一场景 |
| 2 | 模式用错 | 命令行是否显式写了模式 |
| 3 | 随机波动 | 同配置跑三次，看方差 |
| 4 | 真回归 | 以上都排除后才归到算法域 |

前三步都过了，才说这是回归。

| 相邻章 | 边界 |
|---|---|
| [核心栈指南](../03_autonomy/00_guide.md) | 评测调用算法域，不改实现 |
| [仿真指南](../07_autosim/00_guide.md) | 仿真提供物理与传感器 |
| [Autoloop 指南](../10_autoloop/00_guide.md) | 那里收现场数据 |

下一章：[常见问题指南](../12_FAQ/00_guide.md)。
