# 开发工具指南

工具用来构建、验证、回放和看系统状态。工具目录里只有 `rosbag`、`bag_convert`、`datasets` 三个有代码。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看有哪些工具 | [工具概览](01_overview.md) |
| 跑通一次构建与回放 | [开发工具快速开始](02_quickstart.md) |
| 查脚本目录 | [开发脚本](03_dev_scripts.md) |
| 录现场问题 | [录制与回放](04_rosbag.md) |
| 构建与运行容器 | [Docker 脚本](05_docker_scripts.md) |
| 发布数据集 | [数据集发布](06_datasets.md) |
| 找周边包入口 | [周边包入口](07_ecosystem.md) |

看进程与通道用 [系统监控](../system/00_monitor.md) 和 [autolink 工具](../../04_autolink/08_tools.md)。采集闭环见 [数据闭环（autoloop）](../../10_autoloop/01_autoloop.md)。评测见 [实验与评测平台（benchmark）](../../11_benchmark/01_benchmark.md)。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["工具概览"] --> B["开发工具快速开始"] --> C["开发脚本"] --> D["录制与回放"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C process
  class D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

要构建用统一命令行。要看数据在不在用 `autolink channel`。要复现问题用录制回放。要交付环境用容器脚本。

## 三层脚本

| 层 | 位置 | 例子 |
|---|---|---|
| 仓库级 | 根目录 | 统一命令行 |
| 脚本目录 | `scripts/` | 安装、验证、同步 |
| 包内脚本 | 各包 `scripts/` | 组件专用 |

改脚本前先判断属于哪一层。其余八个工具目录目前只有说明文档。
