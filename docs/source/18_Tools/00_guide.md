# 开发工具指南

工具页回答「怎么少花时间」：怎么一键构建、怎么批量验证、怎么回放数据、怎么看系统状态。
工具不是可选项——没有它们，每次改动都要手工重复十步。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 有哪些工具、分别省哪一步 | 本章「六类工具」与[工具概览](01_overview.md) |
| 想先跑通一次构建与回放 | [快速开始](02_quickstart.md) |
| 脚本目录各自做什么 | [开发脚本](03_dev_scripts.md) |
| 现场问题要录下来复盘 | [录制与回放](04_rosbag.md) |
| 要看进程与通道的实时状态 | [系统监控](05_monitor.md) |
| autolink 命令行的完整参数 | [autolink 工具](06_autolink_tools.md) |
| 容器脚本与镜像构建 | [Docker 脚本](07_docker_scripts.md) |
| 数据集怎么发布给本地化后端 | [数据集发布](08_datasets.md) |
| 周边包（autolink、autoviz 等）的入口 | [周边包入口](09_ecosystem.md) |
| 采集数据、复盘失败、做数据闭环 | [数据闭环（autoloop）](10_autoloop.md) |
| 要做仿真对照实验、跑基准指标 | [实验与评测平台（benchmark）](11_benchmark.md) |

工具目录里只有 `rosbag`、`bag_convert`、`datasets` 三个有代码，其余八个只有说明文档。按「已具备」
排期之前先看一眼目录状态。

## 六类工具

| 类别 | 代表 | 减少的工作 |
|---|---|---|
| 构建命令 | 统一命令行 | 手写 cmake 参数 |
| 环境脚本 | 环境加载 | 手工设 PATH |
| 验证脚本 | 各子系统自检 | 手工跑用例 |
| 命令行工具 | 通道与服务调试 | 写临时程序 |
| 容器脚本 | 镜像构建与运行 | 手工拼参数 |
| 数据工具 | 录制、回放、数据集 | 手工转换 |

前两类每人每天都用，后四类按场景使用。

## 三层脚本

| 层 | 位置 | 例子 |
|---|---|---|
| 仓库级 | 根目录 | 统一命令行 |
| 脚本目录 | `scripts/` | 安装、验证、同步 |
| 包内脚本 | 各包 `scripts/` | 组件专用 |

层级越低越专用。改脚本前先判断属于哪一层，避免把仓库级逻辑写进包内。

## 工具选择

按手上的任务选工具，命中一项即可停止：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1{{"要构建或测试？"}} -->|是| A1["统一命令行"]
  Q1 -->|否| Q2{{"要看数据在不在？"}}
  Q2 -->|是| A2["命令行工具"]
  Q2 -->|否| Q3{{"要复现一段问题？"}}
  Q3 -->|是| A3["录制回放"]
  Q3 -->|否| Q4{{"要交付环境？"}}
  Q4 -->|是| A4["容器脚本"]
  Q4 -->|否| A5["按页面目录检索"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A1,A2 entry
  class A3,A4,A5 data
  class Q1,Q2,Q3,Q4 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  N0["概览"]
  N1["快速开始"]
  N2["开发脚本"]
  N3["命令行工具"]
  N4["容器与数据"]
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
  class N0,N1,N3 entry
  class N2 process
  class N4 data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 常见误区

**误区一：以为脚本只是快捷方式。**
脚本固化了参数组合与顺序，是团队一致性的载体。手写命令总会漏项。

**误区二：以为验证脚本可选。**
它是上车前唯一的自动化关口。跳过验证的代价通常在几天后才显现。

**误区三：以为命令行工具只能调试。**
它也是脚本的组成单元：CI 用同一套命令做健康检查。

**误区四：以为数据集是外部资源。**
数据集需要转换、切片、版本管理，属于工具链的一部分。

## 自检清单

- [ ] 知道统一命令行支持哪些子命令
- [ ] 知道验证脚本覆盖哪些子系统
- [ ] 能用命令行观察通道、调用服务
- [ ] 知道录制与回放的用途
- [ ] 知道容器脚本解决什么问题

## 小结

工具分六类三层。它们的作用是「把重复工作固定下来」，让每次改动都有可重复的执行路径。

## 延伸阅读

- 清单：[概览](01_overview.md)
- 最短路径：[快速开始](02_quickstart.md)
- 脚本：[开发脚本](03_dev_scripts.md)
- 下一章：[FAQs 常见问题](../19_FAQs/00_guide.md)
