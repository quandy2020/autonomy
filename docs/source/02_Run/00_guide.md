# 运行部署指南

编译成功之后，把进程按依赖拉起来，让通道互相对上，再确认每一层都在工作。本章只讲运行，不讲安装。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看进程、通道、环境变量 | [进程与环境变量](01_overview.md) |
| 第一次跑通 | [快速运行](02_quickstart.md) |
| 只起一部分，或在容器里跑 | [多进程栈与容器运行时](03_process_docker.md) |
| 接 ROS 数据或跨机 | [ROS 2 集成](04_ros2_integration.md) |
| 确认系统健康 | [运行验证](05_verification.md) |
| 进程在但系统不工作 | [运行故障排查](06_troubleshooting.md) |
| 板端资源够不够 | [板端资源基线](07_board.md) |
| 接真机、换底盘 | [底盘驱动与安全门控](../06_autodriver/01_chassis_hal.md) |

![本章页面按三类问题分栏，底部一行给出第一次上手的顺序](images/fig_chapter_map.png)

| 类别 | 典型症状 | 先查 |
|---|---|---|
| 起不来 | 进程立即退出、`conf not found` | [运行故障排查](06_troubleshooting.md) |
| 起来了但没数据 | 进程在、通道空、`hz` 为零 | [运行验证](05_verification.md) |
| 有数据但行为不对 | 频率偏低、位姿跳变、任务卡住 | [多进程栈与容器运行时](03_process_docker.md) |

## 启动入口

`autolink` 是唯一的命令行工具，`launch` 是它的子命令：

```bash
autolink launch start autonomy.launch
autolink launch list
autolink launch stop
```

`autolink_launch` 在本仓库不存在。旧文档里的 `autolink_launch <file>` 一律改成 `autolink launch start <file>`。

## 四个前提

| 前提 | 具体 | 缺失表现 |
|---|---|---|
| 二进制可见 | `PATH` 含 `build/<preset>/bin` | `autolink: command not found` |
| 启动文件可寻 | `AUTOLINK_LAUNCH_PATH` 含各包 `launch` 目录 | `launch file not found` |
| 配置就绪 | 各域 `conf/*.pb.txt`、`data/maps` | `conf not found` |
| 工作目录正确 | 相对路径以 CWD 为基准 | 找不到相对路径的配置 |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["快速运行"] --> B["运行验证"]
  B --> C["多进程栈"]
  A --> D["进程与环境变量"]
  B --> E["容器运行时"]
  D --> E
  E --> F["板端资源基线"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D,E process
  class C,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次跑通只需[快速运行](02_quickstart.md)与[运行验证](05_verification.md)。出问题直接翻[运行故障排查](06_troubleshooting.md)。

下一章：[核心栈指南](../03_autonomy/00_guide.md)。
