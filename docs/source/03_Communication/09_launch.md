# 启动编排

单个进程能跑起来，不代表一套系统能跑起来。启动编排负责三件事：起哪些进程、按什么顺序、
共享哪些配置。本页说明启动文件的结构与运行方式。

## 启动文件

启动文件是声明式清单，根节点固定为 `<autolink>`，每项是一个 `<module>`。文件不含逻辑，
启动器按顺序读、按顺序拉起。

```xml
<autolink>
  <environment>
    <AUTOLINK_DAG_PATH>/opt/autodriver/dag</AUTOLINK_DAG_PATH>
  </environment>
  <module>
    <name>planning</name>
    <type>binary</type>
    <process_name>autonomy.planning --conf=autonomy.pb.txt</process_name>
    <exception_handler>respawn</exception_handler>
    <respawn_limit>3</respawn_limit>
  </module>
  <module>
    <name>chassis_l1w</name>
    <dag_conf>chassis_l1w.dag</dag_conf>
  </module>
</autolink>
```

两个 `module` 演示了两种写法：`type=binary` 直接执行 `process_name` 这条命令行（按空白
切成 argv，可换行）；不写 `type` 则按 `library` 处理，由 mainboard 加载 `dag_conf` 指定的
DAG，`plugin` 追加 `--plugin`、`sched_name` 追加 `-s`。`<environment>` 下的每个子节点是
一个环境变量，在拉起任何模块之前写入本进程环境。

![模块的两种写法与可写字段](images/fig_launch_anatomy.png)

看右下两张卡：同一份 XML 里可以混用两种写法。binary 适合已经能独立启动的域进程，
library 适合「一个进程装多个组件」的场合，底盘驱动就是用 DAG 把传感器与底盘组件装进
同一个 mainboard。

## 运行方式

```bash
autolink launch start autonomy/system/launch/autonomy.launch
autolink launch start autonomy/system/launch/task.launch
autolink launch stop  autonomy/system/launch/task.launch
```

三种动作同属一个入口：`start` 前台起、`list` 看当前在跑哪几个、`stop` 让它们按序退出。
调试时前台看输出，交付时交给 systemd 或容器 entrypoint 托管。

## 分层组织

仓库的启动文件按层组织，与架构一致：

| 层 | 启动文件 | 包含 |
|---|---|---|
| 系统 | `system/launch/autonomy.launch` | 监控、定位、感知、控制、规划、任务、桥接 |
| 单域 | `planning/launch/planning.launch` | 只起规划进程 |
| 场景 | `examples/*.launch` | 导航、跟随、遥操、建图 |

层之间是包含关系，不是并列关系。系统级文件已经包含单域进程，再单独起单域会重复。
启动器按文件名解析，找不到时依次在 `AUTOLINK_LAUNCH_PATH`（冒号分隔）里查，所以短名
`autonomy.launch` 与带路径的写法都能用。

## 启动顺序

顺序就是 XML 里 `module` 的出现顺序。启动器逐个 `fork/exec`，不等前一个就绪，也没有
`after` 之类的依赖声明。`autonomy.launch` 把 monitor 写在最前，只是为了让监控先看到
后面的进程，不构成任何等待。

这对模块提出一个要求：**启动时不能假设上游已经在跑**。定位、规划在通道没有数据时应
停在等待状态，而不是退出；任务收到目标后要能容忍「位姿还没到」，否则会在开机头几秒
报出一串看不懂的失败。

## 配置与环境

进程的配置由 `process_name` 里的 `--conf=<文件>` 指定，文件相对运行时工作目录解析，
因此启动前要在仓库根，或显式给出绝对路径。启动文件只指定文件路径，不内联参数值——
内联会让同一份配置出现两份来源。

工作目录与环境变量必须在启动前就绪：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
export AUTONOMY_CONFIG_DIR="$HOME/.autonomy/config"
source scripts/setup_environment.bash
```

启动文件里的相对路径以工作目录为基准，因此必须在仓库根执行，或显式给出绝对路径。

## 验证

```bash
autolink launch list
autolink node list
```

第一条应列出刚启动的那份 launch 主进程；第二条应出现 `autonomy.monitor`、
`autonomy.planning`、`autonomy.control` 这类节点名。两条都对，说明启动器与子进程都进了
拓扑。

只出现第一条而 `node list` 为空，是子进程秒退：把该模块的 `process_name` 单独复制出来
跑一次（补上 `--conf`），看它打的第一条错误。这一步能在十秒内区分「配置错」与「启动器
错」。

## 进程退出之后

每个 `module` 可以声明退出后的处理方式，启动器的判断顺序是固定的：

![子进程退出后的四种分支](images/fig_launch_guard.png)

四支里只有第二支会重启。`respawn_limit` 是累计次数，用完就落到最后一支：只记账不重启；
等全部子进程都退出，启动器自己退出。`handler=exit` 是唯一会主动停掉整组的方式，适合
「一个模块死了就不该继续跑」的场景。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 进程立刻退出 | 配置文件缺失 | 检查 `conf` 路径与 `AUTONOMY_CONFIG_DIR` |
| 同一域起两份 | 同时起了系统级与单域文件 | 只保留一个入口 |
| 命令找不到 | 未 source 或 `PATH` 不含产物 | 重新 source |
| 提示 already running，退出码 75 | 同一启动文件已有一份在跑 | `autolink launch list` 查主进程，或换另一个启动文件 |
| 起来后立刻又消失，反复刷 respawn | 缺 `conf` 或 DAG，子进程秒退 | 单独跑 `autonomy.<domain> --conf=...` 看第一条错误 |
| 起了一半就停 | 某个模块写了 `handler=exit` | 改成 `respawn`，或修掉那个模块 |

## 部署时的差异

启动器只有一个：`autolink launch`。CMake 与 Bazel 两种构建产出同一个 `autolink`，
子命令列表也相同，不存在按构建体系切换命令的情形。

| 场景 | 入口 | 日志 |
|---|---|---|
| 开发调试 | autolink launch start | 启动器日志打 stderr，子进程各自落盘 |
| 交付运行 | 同上，交给 systemd 或容器 entrypoint | 同上，另加日志轮转 |
| 仿真联调 | `sim_fullstack.launch` | 终端与文件并用 |

停止用 autolink launch stop：不给文件时按进程名清理，给了只停匹配的那一份。子进程
先收 SIGTERM，3 秒内没退出再 SIGKILL。仿真与真机使用同一套启动结构，差异只在定位
后端与驱动进程，见仿真章节。

## 小结

启动编排只有三条规则：顺序等于书写顺序、模块必须容忍上游未就绪、配置用文件不用内联。
守住这三条，「起不来」与「起来了但没数据」就能分开排查——前者看启动器日志，后者看
单个模块的 `--conf`。

## 延伸阅读

- 进程拓扑： [运行部署章节](../04_Running/00_guide.md)
- 通道与服务： [通道、服务](03_channel.md)
- 仿真启动： [仿真章节](../12_Simulation/00_guide.md)

接下来读：[组件](10_component.md)。
