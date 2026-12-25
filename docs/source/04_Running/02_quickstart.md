# 快速运行

目标：在已经编译好的源码树里，用最少的步骤把栈拉起来并确认它在工作。本页补上两个常被漏掉的前提：
**启动器只有一个入口 autolink launch**，以及**停止必须走 launch 而不是 kill**。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 源码树已编译，产物在 `build/<preset>/bin` | 本页只讲怎么跑，不讲怎么编 |
| 已 `source scripts/setup_environment.bash` | 缺它时库路径不对，进程起不来且报错含糊 |
| 没有残留进程占着同名通道 | 两个栈同时写同一通道时表现为数据错乱而不是启动失败 |

## 问题与适用场景

仓库支持 CMake（`scripts/build_autonomy_autocmake.sh`）与 Bazel（`autolink/setup.bash`）两种构建，
但命令行工具只有一套：两者都把 CLI 编成名为 `autolink` 的单一可执行文件，功能靠子命令区分。

| 层 | CMake 目标 | Bazel 目标 | 产物名 |
|---|---|---|---|
| 命令行工具 | `autolink_cli` | `autolink_cli` | `autolink` |
| 进程管理器 | `autolink_mainboard` | `mainboard` | `mainboard` |
| 桥接 | `autolink_bridge` | `autolink_bridge` | `autolink_bridge` |

## 同一套命令

![启动器只有一个入口](images/fig_launch_cmd.png)

| 用途 | 命令 |
|---|---|
| 启动 | `autolink launch start autonomy.launch` |
| 停止 | `autolink launch stop [file]` |
| 列进程 | `autolink launch list`、`autolink node list` |
| 看通道 | `autolink channel list` |
| 录制 | `autolink recorder record -a -o run.record` |

:::{warning}
**`autolink_launch` 这类名字在本仓库不存在。** `autolink/setup.bash` 里仍写着 `autolink_launch`、
`autolink_node`、`autolink_channel` 等路径，那是 Apollo 时代的旧别名；Bazel 目标表里没有对应 target，
这些路径指向的文件不会被构建出来。旧文档里写 `autolink_launch <file>` 的地方，一律改成
`autolink launch start <file>`。
:::

## 三阶段

![启动的三个阶段与每段的失败特征](images/fig_run_phases.png)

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
| `data/maps` | 关闭时不生成文件，日志却打印 saved |
| `system/conf/autonomy.pb.txt` | 各域 `conf not found` 后退出 |

第三条反而是静默的：定位进程启动时**不检查**保存路径的父目录。
关闭时往不存在的目录写，
`ProtoStreamWriter::Close` 会返回 `false`，但 `CartographerNode::SerializeState` 是 `void`，
这个返回值被丢掉，上层仍然打印 `saved Cartographer state to <path>`。

也就是说：日志没报错不代表存成功。判据只有一个——`ls -lh` 能不能列出文件。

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
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[PATH + LAUNCH_PATH] --> B[autolink launch start]
  B --> C[九个进程]
  C --> D[node list]
  C --> E[channel info]
  E --> F[channel hz]
  F --> G[发 /goal_pose]
  B --> H[autolink launch stop]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,D process
  class A,E,F,G data
  class B,H external
  linkStyle default stroke:#64748b,stroke-width:1.4px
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
| `autolink_launch: command not found` | 照抄了旧文档里的别名 | 改用 `autolink launch start <file>` |
| `launch file not found` | `AUTOLINK_LAUNCH_PATH` 缺包 | 追加该包 launch 目录 |
| 定位进程立即退出 | 缺 `data/maps` | `mkdir -p data/maps` |
| `/cmd_vel` 两个写者 | 同时起了全栈与 `task.launch` | 只留一份 |
| 停不下来 | 直接 kill 过，launch 状态残留 | `autolink launch stop` 后再起 |

## 小结

启动只有一个入口：`autolink launch start <file>`，CMake 与 Bazel 布局都一样。前置四件里最易漏
的是 `data/maps`。停止走 `autolink launch stop`，别 kill。

## 延伸阅读

- 启动文件与互斥：[多进程栈](03_autonomy_process.md)
- 四层验证判据：[运行验证](07_verification.md)
- 环境变量全表：[环境变量](04_environment.md)
- 编译与预设：[编译与模块化](../02_Installation/06_build.md)
