# 导航编排指南

编排决定拿到「去 B 点」之后，谁按什么顺序调用定位、规划、控制，失败了怎么退。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看互斥与准入 | [模块架构](01_architecture.md) |
| 选行为树节点、写节点 | [行为树算法](02_bt_algorithms.md) |
| 看引擎线程与取消语义 | [行为树引擎](03_bt_engine.md) |
| 看单点导航这棵树 | [单点导航树](04_navigate_to_pose.md) |
| 查节点清单与插件注册 | [插件节点](05_bt_plugins.md) |
| 对照 Nav2 行为树 | [导航编排综述](06_survey.md) |

谁能同时跑、谁能收回运动权，由编排层解决。行为树本身不管这两件事。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["模块架构"] --> B["行为树算法"] --> C["行为树引擎"] --> D["单点导航树"] --> E["插件节点"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

一棵典型树：检查定位就绪，计算路径，跟随路径，检查是否到达。任何一步失败，序列中断。

换流程改配置文件，不必改引擎代码。引擎在 `autonomy/task/behavior_tree/`。

有目标却没动时，先查互斥与准入，再查树节点是否返回失败。两套流程同时跑，通常是调度门没拦住。

## 三层分工

| 层 | 内容 | 位置 |
|---|---|---|
| 引擎 | 节点注册、tick、状态 | `autonomy/task/behavior_tree/` |
| 树定义 | 具体导航流程 | 配置文件 |
| 插件节点 | 规划、控制、等待 | 任务域 |

硬编码流程改顺序要改代码。状态机分支多了难维护。本仓库用行为树，是因为导航流程本身就是先做 A、成功再做 B、失败则 C。

取消时执行回调要尽快返回。停在某个节点不往下走，先看该节点的返回状态，再看上游有没有位姿和路径。
