# 快速运行

在已经编译好的源码树里，把栈拉起来并确认它在工作。启动器只有一个入口：`autolink launch`。停止必须走 launch，不要 `kill`。

## 前置条件

| 条件 | 缺失表现 |
|---|---|
| 产物在 `build/<preset>/bin` | 命令找不到 |
| 已 `source scripts/setup_environment.bash` | 库路径不对，进程起不来 |
| 没有残留进程占着同名通道 | 数据错乱，而不是启动失败 |

```bash
export PATH="$PWD/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
mkdir -p data/maps
ls autonomy/system/conf/autonomy.pb.txt
```

定位进程启动时不检查保存路径的父目录。关闭时往不存在的目录写，上层仍可能打印 `saved Cartographer state`。判据是 `ls -lh data/maps` 能否列出文件。

## 启动

![启动器只有一个入口](images/fig_launch_cmd.png)

```bash
autolink launch start autonomy.launch
```

前台运行。健康的两条判据：九个进程都打印启动行；没有进程在反复重启后消失（`respawn` 上限是 3 次）。

不要用 `nohup` 包裹，否则失去 launch 对子进程的管理。

`autolink_launch` 这类名字在本仓库不存在。旧文档里的 `autolink_launch <file>` 改成 `autolink launch start <file>`。

## 验证

另开一个已 source 的终端：

```bash
autolink node list
autolink channel info /cmd_vel
autolink channel hz /cmd_vel
```

三条依次确认：进程在、通道有写者、频率达标。完整判据见[运行验证](05_verification.md)。

## 停止

```bash
autolink launch stop
```

直接杀进程会让录制文件缺少索引、让共享内存段残留，下次启动可能撞上「段已被占用」。

## 常见变体

| 想做的事 | 命令 |
|---|---|
| 只跑导航链 | `AUTOLINK_LAUNCH_PATH=$PWD/autonomy/task/launch autolink launch start task.launch` |
| 无硬件、用仿真 | `autolink launch start sim_fullstack.launch` |
| 回放已录数据 | `autolink launch start replay.launch` |
| 只看监控 | `autolink launch start monitor.launch` |
| 看有哪些进程在跑 | `autolink launch list` |

全栈与 `task.launch` 都含 planning/control，同时起会让 `/cmd_vel` 出现两个写者。仿真启动前要把 `autosim/launch` 加进 `AUTOLINK_LAUNCH_PATH`。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `PATH` | 路径，需含 `build/<preset>/bin` | 二进制可见 | 命令找不到 |
| `AUTOLINK_LAUNCH_PATH` | 冒号分隔路径，无 | XML 搜索根 | 启动文件找不到 |
| 启动文件 | 字符串，`autonomy.launch` | 决定起哪些进程 | 起错会出现两个控制源 |
| `BUILD_GRPC` | CMake BOOL，ON | 决定 bridge 是否存在 | 关掉时栈能起但无对外接口 |

## 使用指南

```bash
export PATH="$PWD/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
mkdir -p data/maps
autolink launch start autonomy.launch
```

另一个终端：

```bash
autolink node list | wc -l
autolink channel hz /cmd_vel
autolink launch stop
```

`node list | wc -l` 应接近 9。明显少于预期说明有域在启动期失败。`hz` 长时间为 0 说明控制没在发。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `autolink: command not found` | PATH 未含产物目录 | 用 `build/release/bin` |
| `autolink_launch: command not found` | 照抄了旧别名 | 改用 `autolink launch start` |
| `launch file not found` | `AUTOLINK_LAUNCH_PATH` 缺包 | 追加该包 launch 目录 |
| 定位进程立即退出 | 缺 `data/maps` | `mkdir -p data/maps` |
| `/cmd_vel` 两个写者 | 同时起了全栈与 `task.launch` | 只留一份 |
| 停不下来 | 直接 kill 过 | `autolink launch stop` 后再起 |

下一步：[多进程栈与容器运行时](03_process_docker.md)。
