# 预测指南

预测把当前观测外推成未来几秒的轨迹。当前版本只有接口与骨架，完整流水线尚未接通。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看预测输出什么、现在能跑什么 | [预测概览](01_overview.md) |
| 确认当前版本边界 | [预测快速开始](02_quickstart.md) |
| 看外推与误差公式 | [预测数学原理](03_math.md) |
| 看预测结果怎么给规划用 | [预测使用指南](04_usage.md) |
| 找接入自己预测器的接口 | [预测架构](05_architecture.md) |
| 选运动模型 | [运动模型](06_motion_models.md) |
| 对照文献方法 | [预测综述](07_survey.md) |

## 现状

| 能力 | 状态 |
|---|---|
| 预测接口 | 已定义 |
| `autonomy_prediction` | 默认参与构建，只含接口与服务器声明 |
| `PredictionServer` | 构造与析构未定义，实例化会在链接期失败 |
| 预测组件 | `prediction_component.*` 为 0 行，不注册组件 |
| 运动模型 | 已实现线性、差速、静止三种 |
| 预测流水线 | 实现待接入 |

运动模型在 `autonomy/common/motion_model/`。当前唯一可用的实质内容是这三种模型。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["预测概览"] --> B["运动模型"]
  B --> C["预测架构"]
  C --> D["预测使用指南"]
  B --> E["预测数学原理"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先读运动模型，再看架构页的扩展点。不要把当前版本当成可验收的预测流水线。
