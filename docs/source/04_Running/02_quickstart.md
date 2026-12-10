# 快速运行

目标：在已经编译好的源码树里，用最少的步骤把栈拉起来并确认它在工作。本页补上两个常被漏掉的前提：
**命令名取决于用哪套构建体系**，以及**停止必须走 launch 而不是 kill**。

## 问题与适用场景

仓库同时支持 CMake（`scripts/build_autonomy_autocmake.sh`）与 Bazel（`autolink/setup.bash`）两种构建。
两者产出的命令行工具不同：CMake 只产一个 `autolink`，用子命令区分功能；Bazel 产出 `autolink_launch`、
`autolink_channel`、`autolink_node` 等若干独立可执行文件。照抄别的文档里的命令，最容易在这里失败。

| 场景 | 用哪套 | 命令形态 |
|---|---|---|
| 日常开发、交付镜像 | CMake | `autolink launch start <file>` |
| 调试 autolink 自身 | Bazel | `autolink_launch <file>` |
| 不确定当前环境 | — | `which autolink_launch` 判断 |

## 两套命令的对照

![两套构建体系的命令](images/fig_launch_cmd.png)

| 用途 | Bazel 布局 | CMake 布局 |
|---|---|---|
| 启动 | `autolink_launch a.launch` | `autolink launch start a.launch` |
| 停止 | `autolink_launch --stop` | `autolink launch stop` |
| 列进程 | `autolink_node list` | `autolink node list` |
| 看通道 | `autolink_channel list` | `autolink channel list` |
| 录制 | `autolink_recorder …` | `autolink recorder …` |

判据只有一条：`which autolink_launch` 有输出就是 Bazel 布局，否则用 `autolink` 子命令。后续页面统一
按 CMake 形态写，Bazel 布局按上表替换即可。

## 三阶段

![三阶段](images/fig_run_phases.png)

### 前置四件

```bash
export PATH="$PWD/build/release/bin:$PATH"      # 预设构建的产物在预设目录下
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
mkdir -p data/maps                               # 定位进程要往里写 pbstream
ls autonomy/system/conf/autonomy.pb.txt          # 配置齐全性自查
```

四处缺一处就起不来：

| 缺什么 | 现象 |
|---|---|
| `PATH` | `autolink: command not found` |
| `AUTOLINK_LAUNCH_PATH` | `launch file not found` |
| `data/maps` | 定位进程启动即退出（它检查父目录） |
| `system/conf/autonomy.pb.txt` | 各域 `conf not found` 后退出 |

第三条最容易漏，且报错信息不指向目录：定位进程在启动时会确认保存路径的父目录存在，不存在
直接失败，而不是静默跳过保存。

### 启动

```bash
autolink launch start autonomy.launch
```

前台运行，日志逐行打印。健康的两条判据：九个进程都打印启动行；没有进程在反复重启后消失
（`respawn` 上限是 3 次）。

如需后台运行，用 `autolink launch start` 后配合 `autolink launch list` 确认在跑；不要用 `nohup` 包裹，
否则失去 launch 对子进程的管理。

### 验证

另开一个终端（source 同一环境）：

```bash
autolink node list
autolink channel info /cmd_vel
autolink channel hz /cmd_vel
```

三条依次确认：进程在、通道有写者、频率达标。完整判据见[运行验证](07_verification.md)。

## 停止

```bash
autolink launch stop
```

不要直接 `kill`。launch 会在停止时按顺序终止子进程并回收；直接杀进程会让录制文件缺少索引、
让共享内存段残留，下次启动可能撞上「段已被占用」。

## 常见变体

| 想做的事 | 命令 |
|---|---|
| 只跑导航链 | `AUTOLINK_LAUNCH_PATH=$PWD/autonomy/task/launch autolink launch start task.launch` |
| 无硬件、用仿真 | `autolink launch start sim_fullstack.launch`（需把 `autosim/launch` 也加进路径） |
| 回放已录数据 | `autolink launch start replay.launch` |
| 只看监控 | `autolink launch start monitor.launch` |
| 看有哪些进程在跑 | `autolink launch list` |

前两条互斥：全栈与 `task.launch` 都含 planning/control，同时起会让 `/cmd_vel` 出现两个写者。

## 数据流与接口

```mermaid
flowchart LR
  A[PATH + LAUNCH_PATH] --> B[autolink launch start]
  B --> C[九个进程]
  C --> D[node list]
  C --> E[channel info]
  E --> F[channel hz]
  F --> G[发 /goal_pose]
  B --> H[autolink launch stop]
```

## 参数

| 项 | 取值 | 说明 | 调错的后果 |
|---|---|---|---|
| `PATH` | `<build>/bin` 或 `build/<preset>/bin` | 二进制可见 | 命令找不到 |
| `AUTOLINK_LAUNCH_PATH` | 冒号分隔的 launch 目录 | XML 搜索根 | 启动文件找不到 |
| 启动文件 | `autonomy.launch` / `task.launch` / `sim_fullstack.launch` … | 决定起哪些进程 | 起错会出现两个控制源 |
| `BUILD_GRPC` | 默认 ON | 决定 `bridge` 是否存在 | 关掉时栈能起但无对外接口 |

## 使用指南

一次跑通的最小序列：

```bash
export PATH="$PWD/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
mkdir -p data/maps
autolink launch start autonomy.launch
# 另一个终端
autolink node list | wc -l
autolink channel hz /cmd_vel
# 结束
autolink launch stop
```

`node list | wc -l` 的数字应接近 9（部分工具节点可能不注册为 autolink node）；明显少于预期说明有域在
启动期失败。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `autolink: command not found` | PATH 未含产物目录 | 用预设目录 `build/release/bin` |
| `autolink_launch: command not found` | 当前是 CMake 布局 | 改用 `autolink launch start` |
| `launch file not found` | `AUTOLINK_LAUNCH_PATH` 缺包 | 追加该包 launch 目录 |
| 定位进程立即退出 | 缺 `data/maps` | `mkdir -p data/maps` |
| `/cmd_vel` 两个写者 | 同时起了全栈与 `task.launch` | 只留一份 |
| 停不下来 | 直接 kill 过，launch 状态残留 | `autolink launch stop` 后再起 |

## 小结

启动命令取决于构建体系：CMake 用 `autolink launch start`，Bazel 用 `autolink_launch`，用
`which autolink_launch` 判断。前置四件里最易漏的是 `data/maps`。停止一定走 launch，别 kill。

## 延伸阅读

- 启动文件与互斥：[多进程栈](03_autonomy_process.md)
- 四层验证判据：[运行验证](07_verification.md)
- 环境变量全表：[环境变量](04_environment.md)
- 编译与预设：[编译与模块化](../02_Installation/06_build.md)
