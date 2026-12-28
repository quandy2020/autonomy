# 地图指南

规划在地图上搜路径，控制在地图上判安全，任务在地图上判到达。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看数据怎么流、层顺序 | [地图架构](01_architecture.md) |
| 看有哪些组件、谁更新谁 | [地图组件总览](02_map_components.md) |
| 读代价 0–255、配膨胀 | [代价地图](03_costmap2d.md) |
| 看多层栅格数据结构 | [多层栅格地图](04_grid_map.md) |
| 查距离与梯度从哪来 | [ESDF 距离场](05_esdf.md) |
| 对照四种表示的量纲 | [地图表示综述](06_survey.md) |

代价是 0–255 的无量纲值。ESDF 是米。未更新格是哨兵值，不是真距离。

## 四种表示

| 表示 | 量纲 | 主要消费者 |
|---|---|---|
| 占据栅格 | `int8`：`-1` / `0–100` | 全局规划 |
| 代价地图 | `0–255`，无量纲 | 局部规划、控制 |
| 多层高程栅格 | 每格一个浮点 | 越野、坡道 |
| ESDF | 米 | 需要距离场的规划 |

四者不是替代关系。把代价当距离插值不会报错，但结果是错的。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["地图架构"] --> B["地图组件总览"] --> C["代价地图"] --> D["多层栅格地图"] --> E["ESDF 距离场"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

平地场景用占据栅格加代价地图。有坡道再加高程。需要禁行区再叠加语义层。

先看架构理解数据流，再按表示进对应页。规划穿墙时先查层顺序，再改膨胀参数。
