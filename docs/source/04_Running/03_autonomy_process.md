# 多进程栈

多进程栈的价值是故障隔离与独立部署，代价是必须显式满足数据依赖。本页按 `autonomy/system/launch/`
下真实的启动文件讲「怎么只起一部分」以及「为什么不能随便拼」。

## 问题与适用场景

同一套二进制要支持四种用法：全栈跑通、只联调导航链、跑某个场景、补一个专项工具。四者的差别不在
命令行，而在「起哪几个 `<module>`」。用一份文件加注释切换会改到共享文件；各自写一份又容易重复启动
同一个域。仓库的做法是四类文件各管一摊，并在文件头注释里写清互斥关系。

| 场景 | 用哪个文件 | 进程数 |
|---|---|---|
| 完整栈（含监控、录制） | `system/launch/autonomy.launch` | 9 |
| 只联调导航链 | `task/launch/task.launch` | 3 |
| 单域、专项 | `planning/launch/`、`control/launch/`、`system/launch/{recorder,replay,safety,monitor}.launch` | 1 |
| 场景验证 | `system/launch/examples/{slam,navigation,follow,teleop}.launch` | 4–7 |
| 仿真全栈 | `system/launch/sim_fullstack.launch` | 5–6 |

## 四类启动文件

![启动文件的四种粒度](images/fig_launch_layers.png)

### 完整栈是扁平清单

`autonomy.launch` 里没有 `<include>`，九个 `<module>` 平铺写出，顺序按层次排：

| 顺序 | 模块 | 启动的命令 |
|---|---|---|
| 1 | `monitor` | `autonomy.monitor --conf=monitor.pb.txt` |
| 2 | `recorder` | `autoloop.recorder --conf=recorder.pb.txt` |
| 3 | `localization` | `autonomy.localization --localization_mode=cartographer --configuration_basename=autosim_2d.lua --save_state_filename=data/maps/cartographer.pbstream` |
| 4 | `audio` | `audio/dag/audio.dag` |
| 5 | `perception` | `autonomy.perception --conf=autonomy.pb.txt` |
| 6 | `control` | `autonomy.control --conf=autonomy.pb.txt` |
| 7 | `planning` | `autonomy.planning --conf=autonomy.pb.txt` |
| 8 | `task` | `autonomy.task`（无 `--conf`，读 `task/conf/`） |
| 9 | `bridge` | `autonomy.bridge --conf=bridge.pb.txt` |

两处值得注意。其一，`task` 是唯一不带 `--conf` 的模块——它按 `task/conf/` 目录约定加载，传了也不会被
读。其二，`localization` 的命令行把三个关键参数都写死在启动文件里（模式、Lua 配置名、状态文件
路径），换后端要改启动文件而不是改配置。

文件头注释还列了三类「这里不启动」的进程：`autodriver`/chassis、`replay`/`sim_fullstack`，以及
Argus/Atlas 后端（换 `process_name` 即可，见 `localization_*.launch`）。

### 导航子栈不是「单进程」

`task/launch/task.launch` 的文件头写的是「Navigation task stack: planning + control + task
(one-shot)」——它一次拉起三个进程。原因是 `navigate_to_pose` 这棵行为树需要三个 action server
同时在线，只起 `task` 会直接卡在 `ComputePathToPose` 上。

这条最容易被误解：以为「只起任务」等于「只起一个进程」，实际是三个。

### 互斥关系

文件头注释把互斥写得很明确：

| 文件 | 互斥对象 | 冲突表现 |
|---|---|---|
| `autonomy.launch` | `task.launch`、`examples/*.launch`、`exploration.launch` | 同域被启动两次 |
| `task.launch` | `autonomy.launch`、`exploration.launch` | planning/control 重复 |
| `examples/*.launch` | 彼此之间、与完整栈 | 两个控制指令源 |
| `replay.launch` | `sim_fullstack.launch` | 两者都占据 L0 数据源 |

「两个控制指令源」的表现很典型：车自己在动，`/cmd_vel` 有两个写者，谁最后写入谁生效。用
`autolink channel info /cmd_vel` 看写者数量就能确诊。

## 崩溃重启策略

![respawn 与 exit](images/fig_respawn_policy.png)

九个模块全部是 `exception_handler=respawn`、`respawn_limit=3`：

```xml
<module>
  <name>planning</name>
  <type>binary</type>
  <process_name>autonomy.planning --conf=autonomy.pb.txt</process_name>
  <exception_handler>respawn</exception_handler>
  <respawn_limit>3</respawn_limit>
</module>
```

唯一例外是 `sim_fullstack.launch` 里的 `autosim` 模块：`exception_handler=exit`。理由是它是 L0 数据
源，重启后内部状态与上层不同步，宁可整栈停。

这条差异给出一个判读规则：某域被重启 3 次后不再出现在 `node list` 里，说明它在**启动阶段**就失败
（配置或插件），而不是运行期偶发。此时看该域自己最后一次退出的日志。

## 数据依赖而非启动依赖

| 域 | 依赖的数据 | 缺失时的表现 |
|---|---|---|
| planning | `/map`、TF、定位位姿 | 有目标但无轨迹，`/global_costmap` 为空 |
| control | `/plan` | 无 `/cmd_vel` 输出 |
| task | planning + control 的 action | 目标下发后立即失败 |
| perception | 相机/激光通道 | 检测通道为空 |
| bridge | 各域通道 | RPC 超时或业务失败 |

依赖是数据依赖，不是启动依赖：control 可以先起，但没有 `/plan` 时它只是不输出。这种「沉默降级」
让顺序错误的代价从崩溃变成不工作，所以必须主动验证（见[运行验证](07_verification.md)）。

## 启动顺序与前提

文件头注释列出的前提有四类：

| 前提 | 具体要求 |
|---|---|
| PATH | `export PATH=$PWD/build/bin:$PATH`（安装后为 `<prefix>/bin`） |
| 环境 | `export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/system/launch` |
| 目录 | `mkdir -p data/maps`（localization 会写 `cartographer.pbstream`） |
| 配置 | `system/conf/{autonomy,monitor}.pb.txt`、`task/conf/*`、`audio/dag/audio.dag`、`bridge/conf/bridge.pb.txt` |

`AUTOLINK_LAUNCH_PATH` 是 `autolink launch` 的搜索根：用到的每个包的 `launch` 目录都要进这个路径，
否则 `autolink launch start autonomy.launch` 会报找不到文件。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[autolink launch] --> B[解析 XML 的 module 列表]
  B --> C[按顺序 spawn 进程]
  C --> D[注册 respawn 策略]
  D --> E{进程退出?}
  E -->|respawn| C
  E -->|超过 respawn_limit| F[标记失败，不再拉起]
  E -->|exit| G[不重启]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,D,G process
  class E decision
  class F failure
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `exception_handler` | launch 属性，字符串：`respawn` 或 `exit` | 子进程异常退出后的处置 | 数据源用 `respawn` 会掩盖状态不同步 |
| `respawn_limit` | launch 属性，整数 | 重启次数上限 | 过大时反复重启刷日志 |
| `process_name` | launch 属性，字符串 | 要启动的命令行 | 换后端/换配置只改这一行；改错则整段起不来 |
| `dag_conf` | launch 属性，路径 | DAG 文件（如 audio） | 与 `type=binary` 二选一，同时给时以 DAG 为准 |
| `AUTOLINK_LAUNCH_PATH` | 环境变量，路径 | launch 文件的搜索根 | 缺包路径时报找不到文件 |

## 使用指南

本地开发的最小启动：

```bash
export PATH=$PWD/build/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/system/launch
mkdir -p data/maps
autolink launch start autonomy.launch
```

只跑导航链（含规划与控制）：

```bash
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/task/launch
autolink launch start task.launch
```

确认起的是哪几个进程：

```bash
autolink node list
autolink launch list
```

第一条按进程看，第二条按 launch 记录看。两者数量不一致时，通常是某个模块 spawn 后立即退出并
用掉了 respawn 次数。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `launch file not found` | `AUTOLINK_LAUNCH_PATH` 没含对应包 | 补路径再启动 |
| 某域反复重启后消失 | 启动期失败（配置/插件） | 看该域退出日志 |
| `/cmd_vel` 有两个写者 | 同时起了两份控制 | 只保留一份（见互斥表） |
| 任务卡在计算路径 | 只起了 `task` 没起 planning/control | 用 `task.launch` 而非单进程 |
| 定位没写地图文件 | `data/maps` 不存在 | `mkdir -p data/maps` |
| bridge 起不来 | 构建时 `BUILD_GRPC=OFF` | 用 `-DBUILD_GRPC=ON` 重编 |
| 仿真与回放同时跑 | 两者都占 L0 | 只保留一个 |

## 小结

四类启动文件各管一摊：完整栈是 9 个模块的扁平清单，`task.launch` 是 planning+control+task 三进程，
`examples/` 是场景，`{recorder,replay,safety,monitor}` 是专项。九个模块都是 respawn/3 次，只有仿真
里的 autosim 用 exit。域间是数据依赖而非启动依赖，顺序错的表现是「不工作」而不是崩溃。

## 延伸阅读

- 四层验证方法：[运行验证](07_verification.md)
- 环境变量与布局：[环境变量](04_environment.md)
- 容器里如何启动：[Docker 运行时](05_docker_runtime.md)
- 与 ROS 2 的共存：[ROS 2 集成](06_ros2_integration.md)
