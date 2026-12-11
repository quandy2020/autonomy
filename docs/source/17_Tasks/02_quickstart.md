# 快速开始

目标：在一个已仿真起来的栈上起任务栈、下一个目标、看到状态回传。本页所有路径与命令都取自
`autonomy/task/launch/task.launch` 的头部注释与模块定义。

![task.launch 起三个进程、接两个目标通道](images/fig_task_launch.png)

`task.launch` 不是「任务」一个进程，而是 `planning + control + task` 三个二进制的组合；
模块全部带 `respawn_limit=3`。右下角那条是最容易踩的：它不能和 `autonomy.launch` 同时跑。

## 起任务栈

```bash
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/task/launch
autolink launch start task.launch
```

| 变量 | 值 | 作用 |
|---|---|---|
| `PATH` | `build/autonomy/bin` | 找到 `autonomy.planning` / `autonomy.control` / `autonomy.task` |
| `AUTOLINK_LAUNCH_PATH` | `$PWD/autonomy/task/launch` | 找到 `task.launch` |

产物目录取决于构建方式，两种都合法：

| 构建方式 | 二进制目录 |
|---|---|
| 默认 `cmake -S . -B build` | `build/autonomy/bin` |
| `cmake --preset release` | `build/release/bin` |
| `cmake --preset autonomy-minimal` | `build/autonomy-minimal/bin` |
| `cmake --preset jdr-board` | `build/jdr-board/bin` |

`CMakePresets.json` 的 `binaryDir` 就是 `build/<预设名>`。先 `ls build/*/bin` 看清楚再 export，
比记口诀可靠。

三条命令的分工：第一条进仓库根，第二条让二进制可见，第三条才真正拉起进程。

:::{warning}
**路径是 `autonomy/task/launch/`，不是 `autonomy/system/launch/`。** 后者放的是
`autonomy.launch`、`exploration.launch`、`safety.launch` 等整栈入口，里面**没有** `task.launch`。
写错目录的症状是 `Cannot find launch file`。
:::

## 前置条件

| 条件 | 检查 |
|---|---|
| 仿真在跑 | `autosim` 以 `MODE=nav` 启动，机器人 + 环境都在 |
| 配置就位 | `system/conf/autonomy.pb.txt`（规划/控制）、`task/conf/*`（BT） |
| 二进制可见 | `which autonomy.task` 有输出 |

`MODE=nav` 与 `MODE=slam` 的差别在这里很关键：`nav` 直接用真值地图，`slam` 由定位模块管
`map→odom`。任务栈本身两种都能跑，但要先确定定位来源。

## 确认起来了

```bash
autolink node list | grep -E 'planning|control|task'
```

三个名字都应出现。少一个说明那个模块启动失败——因为三个模块各自独立起进程，一个失败不影响
另外两个启动，所以「进程在但功能不全」是常见状态，必须逐个确认。

| 检查 | 方法 | 判据 |
|---|---|---|
| 进程在 | `autolink node list` | 三个名字都在 |
| 动作服务在 | `autolink action list` | 出现 `NavigateToPose` 等 |
| 配置加载 | 启动日志 | 有 `autonomy.pb.txt` 的绝对路径 |

## 下目标

任务栈有两个目标通道，语义不同：

| 通道 | 语义 | 谁发 |
|---|---|---|
| `/goal_pose` | 单点，一次一个 `PoseStamped` | autoviz 的 2D Goal Pose 工具 |
| `/goal_poses` | 多点队列，整条替换；**发空数组即取消** | 上层调度 |

`/goal_poses` 的「空数组即取消」是一处刻意设计：它让取消不需要额外的服务调用。反过来，误发一个
空数组会把正在执行的多点任务直接取消掉。

也可以用 action 直接下发：

```bash
autolink action list | grep -i navigate
autolink action info /navigate_to_pose
autolink action send_goal /navigate_to_pose '{"pose": {"header": {"frame_id": "map"}}}' \
  --type automsgs.actions.NavigateToPoseAction.Goal
```

`send_goal` 有三个参数：动作名（位置参数）、JSON（位置参数，缺省 `{}`）、`--type`（目标类型）。
`--descriptor-set` 用于在没有内置描述符时提供 `FileDescriptorSet`。

动作名带前导斜杠：`/navigate_to_pose` 与 `/navigate_through_poses` 分别对应单点与多点，取自
`navigation/constants.hpp` 的 `kNavigatorNavigateToPose` / `kNavigatorNavigateThroughPoses`。
少写斜杠就是另一个名字，症状是「动作找不到」。

:::{note}
先 `action info` 看清目标类型再发。JSON 里的字段名必须与 proto 完全一致，写错的字段不会变成
「默认值」那么无害——它会让你以为下发成功了，实际目标里少了那一项。
:::

## 观察状态

| 通道 | 内容 |
|---|---|
| `/plan` | 全局路径 |
| `/cmd_vel` | 速度指令 |
| `/tf` | `map→odom→base_footprint→base_link` |

三者按顺序确认：有路径说明规划通了，有速度说明控制拿到了路径，`/tf` 完整说明坐标系没断。

## 停止

```bash
autolink launch stop task.launch
```

## 失败模式

| 现象 | 原因 | 判据 |
|---|---|---|
| `Cannot find launch file` | 路径写成 `system/launch` | 文件实际在 `task/launch` |
| `autonomy.task: not found` | `PATH` 没含实际产物目录 | `ls build/*/bin` |
| 只有两个进程 | 第三个启动失败 | `node list` 缺哪一个 |
| 请求偶尔报忙 | 同时起了 `autonomy.launch` | 两个 TaskServer 抢槽 |
| 有路径但不动 | 控制没拿到或检查器未满足 | `/cmd_vel` 是否全零 |
| 发目标后无反应 | 字段名与 proto 不一致 | `action info` 对照 |

## 失效条件

| 条件 | 后果 |
|---|---|
| 与 `autonomy.launch` 同时运行 | 两个 TaskServer 抢同一个互斥槽 |
| `AUTOLINK_LAUNCH_PATH` 指向 `system/launch` | 找不到 `task.launch` |
| `PATH` 指向的构建目录与实际不符 | 三个二进制都找不到 |
| 多点任务误发空 `/goal_poses` | 正在跑的任务被取消 |

## 小结

起任务栈三步：进仓库根、把实际产物目录（`build/autonomy/bin` 或 `build/<预设>/bin`）加进 `PATH`、
`autolink launch start task.launch`。
它拉起 planning/control/task 三个进程，接 `/goal_pose` 与 `/goal_poses` 两个目标通道，且不能与
`autonomy.launch` 同时运行。

## 延伸阅读

- 任务接口字段：[任务接口参考](07_api_reference.md)
- 执行互斥：[执行模式](06_execution_modes.md)
- 单点导航树：[单点导航树](../16_Navigator/04_navigate_to_pose.md)

接下来读：[任务类型](03_task_types.md)。
