# 导航编排指南

编排回答一个问题：**拿到「去 B 点」之后，谁按什么顺序调用定位、规划、控制，失败了怎么退。**
它不实现算法，只决定顺序与条件。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 为什么不用状态机或硬编码流程 | 本章「为什么用行为树」 |
| 有目标却没动、或者两套流程同时跑 | [模块架构](01_architecture.md) 的互斥与准入 |
| 行为树节点怎么选、怎么写 | [行为树算法](02_bt_algorithms.md) |
| 引擎的线程模型与取消语义 | [行为树引擎](03_bt_engine.md) |
| 单点导航这棵树到底长什么样 | [单点导航树](04_navigate_to_pose.md) |
| 节点清单与插件注册 | [插件节点](05_bt_plugins.md) |
| 与 Nav2 行为树方案的差异 | [导航编排综述](06_survey.md) |

编排是两个具体问题的答案：**谁能同时跑**（互斥与准入）与**谁能收回运动权**（调度门）。
这两件事行为树本身管不了，必须在编排层解决。

## 为什么用行为树

| 方案 | 优点 | 缺点 |
|---|---|---|
| 硬编码流程 | 简单直接 | 改顺序要改代码 |
| 状态机 | 状态可枚举 | 分支爆炸后难维护 |
| 行为树 | 结构可视化、节点可复用 | 需要理解执行语义 |

本仓库选择行为树：导航流程天然是「先做 A，成功再做 B，失败则 C」的树形结构。

## 三个层次

| 层 | 内容 | 位置 |
|---|---|---|
| 引擎 | 节点注册、tick、状态 | `autonomy/task/behavior_tree/` |
| 树定义 | 具体的导航流程 | 配置文件 |
| 插件节点 | 规划、控制、等待等动作 | 任务域 |

三者分离的好处是「换流程不改代码」：改配置文件即可调整顺序。

## 一棵典型树

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["检查定位是否就绪"] --> B["计算路径"]
  B --> C["跟随路径"]
  C --> D["检查是否到达"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

四个节点对应四件事：前置条件、规划、控制、判定。任何一步失败，序列中断，由上层决定恢复
策略。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  N0["架构"]
  N1["算法总览"]
  N2["引擎"]
  N3["单点导航树"]
  N4["插件节点"]
  N0 --> N1
  N1 --> N2
  N2 --> N3
  N3 --> N4

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class N0 entry
  class N1,N2,N3 process
  class N4 data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先看整体结构，再看引擎语义，最后看具体节点。
