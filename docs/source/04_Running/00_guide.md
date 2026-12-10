# 运行部署指南

编译成功之后，真正的难点才开始：把九个进程按依赖顺序拉起来，让它们的通道互相对上，再确认每一层
都在按预期节奏工作。本章只讲运行，不讲安装。

## 问题与适用场景

运行阶段的故障有一个共同特征：**大多数错误不会让进程崩溃，只会让它「安静地不工作」**。数据依赖
缺失时控制器照样起、照样打日志，只是不输出速度。因此本章不按「步骤」组织，而按「遇到什么问题」
组织——先判断属于哪一类，再翻对应页。

| 你遇到的问题 | 读哪一页 | 编号 |
|---|---|---|
| 第一次跑通，不知道从哪下手 | 快速运行 | 4.3 |
| 谁依赖谁、能否只起一部分 | 多进程栈 | 4.4 |
| 换机器、换目录、命令找不到 | 环境变量 | 4.5 |
| 容器里跑，数据进不来 | 容器运行时 | 4.6 |
| 要接 ROS 生态或复用数据集 | ROS 2 集成 | 4.7 |
| 起来之后怎么确认健康 | 运行验证 | 4.8 |
| 进程在但系统不工作 | 故障排查 | 4.9 |
| 板端能吃多少资源 | 板端资源基线 | 4.10 |

![本章的页面路由](images/fig_chapter_map.png)

## 三类问题，三张表

| 类别 | 典型症状 | 先查 |
|---|---|---|
| 起不来 | 进程启动后立即退出、`conf not found` | 故障排查的进程类 |
| 起来了但没数据 | 进程在、通道空、`hz` 为零 | 运行验证的前三层 |
| 有数据但行为不对 | 频率偏低、位姿跳变、任务卡住 | 多进程栈的数据依赖 |

三类混在一起查是最常见的浪费：拿「行为不对」的现象去翻「起不来」的排查表，永远找不到原因。

## 启动入口取决于构建体系

这一点必须写在最前面，因为它是照抄命令时第一个会踩的坑：

| 构建体系 | 启动命令 | 来自 |
|---|---|---|
| CMake（`scripts/build_autonomy_autocmake.sh`） | `autolink launch start <file>` | 单一 `autolink` 可执行文件 + `launch` 子命令 |
| Bazel（`autolink/setup.bash`） | `autolink_launch <file>` | 独立可执行文件 `bazel-bin/autolink/tools/autolink_launch` |

$$
\text{命令}=\begin{cases}
\texttt{autolink launch start} & \text{CMake 布局}\\
\texttt{autolink\_launch} & \text{Bazel 布局}
\end{cases}
$$

判据一行就够：`which autolink_launch` 有输出即 Bazel 布局。两者读同一份 XML，差别只在进程管理方式：
`autolink launch` 管子进程生命周期（可 `stop`、可 `list`），`autolink_launch` 是前台直跑。

## 四个前提

启动前必须就绪，缺一项都会导致「起不来」或「起来了没数据」：

| 前提 | 具体 | 缺失表现 |
|---|---|---|
| 二进制可见 | `PATH` 含 `<build>/bin` 或 `build/<preset>/bin` | `autolink: command not found` |
| 启动文件可寻 | `AUTOLINK_LAUNCH_PATH` 含各包 `launch` 目录 | `launch file not found` |
| 配置就绪 | 各域 `conf/*.pb.txt`、`data/maps` 目录 | `conf not found`；定位进程直接退出 |
| 工作目录正确 | 相对路径以 CWD 为基准 | 找不到相对路径的配置与数据 |

第四条容易被忽略：`process_name` 里的 `--conf=monitor.pb.txt` 是相对路径，由 `LoadModuleConf` 按五道闸
解析；换工作目录后同一条命令可能命中另一个文件。

## 不要同时起两套

系统级启动文件已经包含单域进程。再单独起单域文件会造成同名通道出现两套写者，表现为数据抖动、
任务状态互相覆盖。判断方法是 `autolink node list` 里出现重复节点名，或用
`autolink channel info /cmd_vel` 看到两个 `Publishers`。

场景文件（slam / navigation / follow / teleop）同理：它们各自包含完整栈，不能互相叠加。

## 阅读顺序

```text
快速运行(4.3) ──▶ 运行验证(4.8) ──▶ 多进程栈(4.4) 按需裁剪
      │                 │
      └─▶ 环境变量(4.5) ─┴─▶ 容器运行时(4.6) ──▶ 板端资源(4.10)
```

第一次跑通只需 4.3 与 4.8；要上车、裁剪或换平台再看中间几页；出问题直接进 4.9。

## 数据流与接口

```mermaid
flowchart LR
  A[PATH + LAUNCH_PATH] --> B[启动文件]
  B --> C[九个进程]
  C --> D[通道拓扑]
  D --> E[频率]
  E --> F[闭环]
```

## 参数

| 项 | 作用 | 常见错误 |
|---|---|---|
| `PATH` | 命令可见 | 用 `build/bin` 而实际产物在 `build/<preset>/bin` |
| `AUTOLINK_LAUNCH_PATH` | XML 搜索根 | 只加了当前包，漏了被引用的包 |
| 工作目录 | 相对路径基准 | 在 `build/` 里执行导致配置落到别处 |
| 启动文件 | 决定起哪些进程 | 全栈与子栈同时起 |

## 使用指南

最短路径（CMake 布局）：

```bash
export PATH="$PWD/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
mkdir -p data/maps
autolink launch start autonomy.launch
```

判断自己处在哪套布局：

```bash
which autolink_launch && echo 'Bazel layout' || echo 'CMake layout'
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `autolink_launch: not found` | 当前是 CMake 布局 | 改用 `autolink launch start` |
| `autolink: not found` | PATH 未含产物目录 | 检查预设目录 |
| `launch file not found` | `AUTOLINK_LAUNCH_PATH` 不完整 | 补上各包 launch 目录 |
| 通道出现两个写者 | 起了两套栈 | 只留一份 |
| 定位进程立即退出 | 缺 `data/maps` | `mkdir -p data/maps` |

## 小结

运行只有一件事：让进程按依赖起来、让通道对上、让节奏符合预期。三类问题（起不来、没数据、行为
不对）分别指向三张表。启动命令取决于构建体系，用 `which autolink_launch` 一行判断。

## 延伸阅读

- 最短启动：[快速运行](02_quickstart.md)
- 进程与互斥：[多进程栈](03_autonomy_process.md)
- 分层验证：[运行验证](07_verification.md)
- 板端交付：[嵌入式板端](../02_Installation/09_embedded_board.md)
