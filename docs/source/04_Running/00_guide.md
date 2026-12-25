# 运行部署指南

编译成功之后，真正的难点才开始：把九个进程按依赖拉起来，让它们的通道互相对上，再确认每一层都在
按预期节奏工作。本章只讲运行，不讲安装。

## 本章解决什么

运行阶段的故障有一个共同特征：大多数错误不会让进程崩溃，只会让它「安静地不工作」。数据依赖缺失
时控制器照样起、照样打日志，只是不输出速度。因此本章不按「步骤」组织，而按「遇到什么问题」组织。

| 你手上的问题 | 读哪一页 |
|---|---|
| 九个进程各管什么、先看全图 | [运行概览](01_overview.md) |
| 第一次跑通，不知道从哪下手 | [快速运行](02_quickstart.md) |
| 谁依赖谁、能否只起一部分 | [多进程栈](03_autonomy_process.md) |
| 换机器、换目录、命令找不到 | [环境变量](04_environment.md) |
| 容器里跑，数据进不来 | [容器运行时](05_docker_runtime.md) |
| 要接 ROS 生态或复用数据集 | [ROS 2 集成](06_ros2_integration.md) |
| 起来之后怎么确认健康 | [运行验证](07_verification.md) |
| 进程在但系统不工作 | [故障排查](08_troubleshooting.md) |
| 板端能吃多少资源 | [板端资源基线](09_board_task_launch_benchmark.md) |
| 接真机、换底盘、里程计不动 | [底盘驱动与安全门控](10_chassis_hal.md) |

![本章页面按三类问题分栏，底部一行给出第一次上手的顺序](images/fig_chapter_map.png)

三类问题分开查，是本章的第一个方法：

| 类别 | 典型症状 | 先查 |
|---|---|---|
| 起不来 | 进程启动后立即退出、`conf not found` | 故障排查的进程类 |
| 起来了但没数据 | 进程在、通道空、`hz` 为零 | 运行验证的前三层 |
| 有数据但行为不对 | 频率偏低、位姿跳变、任务卡住 | 多进程栈的数据依赖 |

拿「行为不对」的现象去翻「起不来」的排查表，是最常见的浪费。

## 启动入口只有一个

`autolink` 是唯一的命令行工具，`launch` 是它的子命令：

```bash
autolink launch start autonomy.launch   # 起
autolink launch list                    # 看
autolink launch stop [file]             # 停
```

CMake 与 Bazel 两种构建产出的都是这个 `autolink`：CMake 的目标是 `autolink_cli`（`OUTPUT_NAME autolink`），Bazel 的目标同名。功能靠子命令区分，不存在第二套命令形态。

:::{warning}
**`autolink_launch` 在本仓库不存在。** `autolink/setup.bash` 里保留了 Apollo 时代的别名路径（`autolink_launch`、`autolink_node`、`autolink_channel` 等），但 Bazel 目标表里没有对应 target，构建不会产出这些文件。旧文档写 `autolink_launch <file>` 的地方，一律改成 `autolink launch start <file>`。
:::

## 四个前提

启动前必须就绪，缺一项就会「起不来」或「起来了没数据」：

| 前提 | 具体 | 缺失表现 |
|---|---|---|
| 二进制可见 | `PATH` 含 `<build>/bin` 或 `build/<preset>/bin` | `autolink: command not found` |
| 启动文件可寻 | `AUTOLINK_LAUNCH_PATH` 含各包 `launch` 目录 | `launch file not found` |
| 配置就绪 | 各域 `conf/*.pb.txt`、`data/maps` 目录 | `conf not found`；定位进程直接退出 |
| 工作目录正确 | 相对路径以 CWD 为基准 | 找不到相对路径的配置与数据 |

第四条容易被忽略：`process_name` 里的 `--conf=monitor.pb.txt` 是相对路径，由 `LoadModuleConf` 按
五道闸解析；换工作目录后同一条命令可能命中另一个文件。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["快速运行"] --> B["运行验证"]
  B --> C["多进程栈（按需裁剪）"]
  A --> D["环境变量"]
  B --> E["容器运行时"]
  D --> E
  E --> F["板端资源基线"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D,E process
  class C,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次跑通只需「快速运行」与「运行验证」；要上车、裁剪或换平台再看中间几页；出问题直接翻
「故障排查」。

## 常见误区

**误区一：以为进程起来就等于系统在跑。** 九个进程里有五个会在缺数据时静默等待，日志干净、通道
为空。判定要看通道，不看进程数。

**误区二：同时起全栈与单域。** 系统级启动文件已含单域进程，再起一份会出现两个写者，表现为数据
抖动、任务状态互相覆盖。判断方法：`autolink node list` 出现重复节点名，或
`autolink channel info /cmd_vel` 显示两个 publisher。

**误区三：场景文件可以叠加。** slam / navigation / follow / teleop 各自是完整栈，不能互相套。

**误区四：以为有两套命令。** 启动器只有一个 `autolink`，`launch` 是它的子命令；
旧文档里的 `autolink_launch` 是 Apollo 时代的别名，本仓库不产出。

## 自检清单

- [ ] `which autolink` 指向本次构建的产物
- [ ] `AUTOLINK_LAUNCH_PATH` 覆盖所有被引用的 `launch` 目录
- [ ] 当前目录是仓库根，`data/maps` 已存在
- [ ] 只起了一套栈，`node list` 没有重复名字
- [ ] `channel hz` 的读数与传感器标称频率一致
- [ ] 出了故障能说清它属于「起不来 / 没数据 / 行为不对」中的哪一类

## 小结

运行只有一件事：让进程按依赖起来、让通道对上、让节奏符合预期。三类问题分别指向三张表；启动
启动只有一条命令：`autolink launch start <file>`；停止用 `autolink launch stop`，别 kill。

## 延伸阅读

- 最短启动：[快速运行](02_quickstart.md)
- 进程与互斥：[多进程栈](03_autonomy_process.md)
- 分层验证：[运行验证](07_verification.md)
- 下一章：[autonomy 框架](../05_Framework/00_guide.md)

