# 多进程栈与容器运行时

多进程栈把故障隔离开，容器再把环境隔离开。两者的坑都在边界上：数据依赖要在启动文件里显式满足，挂载与共享内存要在容器里显式给出。

多进程栈的价值是故障隔离与独立部署，代价是必须显式满足数据依赖。本页按 `autonomy/system/launch/`
下真实的启动文件讲「怎么只起一部分」以及「为什么不能随便拼」。

## 多进程栈

### 问题与适用场景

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

### 四类启动文件

![启动文件的四种粒度](images/fig_launch_layers.png)

### 完整栈是扁平清单

`autonomy.launch` 里没有 `<include>`，9 个 `<module>` 平铺写出，顺序按层次排：

| 顺序 | 模块 | 启动的命令 |
|---|---|---|
| 1 | `monitor` | `autonomy.monitor --conf=monitor.pb.txt` |
| 2 | `recorder` | `autoloop.recorder --conf=recorder.pb.txt` |
| 3 | `localization` | `autonomy.localization`，参数见下方命令块 |
| 4 | `audio` | `audio/dag/audio.dag` |
| 5 | `perception` | `autonomy.perception --conf=autonomy.pb.txt` |
| 6 | `control` | `autonomy.control --conf=autonomy.pb.txt` |
| 7 | `planning` | `autonomy.planning --conf=autonomy.pb.txt` |
| 8 | `task` | `autonomy.task`（无 `--conf`，读 `task/conf/`） |
| 9 | `bridge` | `autonomy.bridge --conf=bridge.pb.txt` |

`localization` 的完整命令行：

```bash
autonomy.localization --localization_mode=cartographer \
  --configuration_basename=autosim_2d.lua \
  --save_state_filename=data/maps/cartographer.pbstream
```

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

### 崩溃重启策略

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

### 数据依赖而非启动依赖

| 域 | 依赖的数据 | 缺失时的表现 |
|---|---|---|
| planning | `/map`、TF、定位位姿 | 有目标但无轨迹，`/global_costmap` 为空 |
| control | `/plan` | 无 `/cmd_vel` 输出 |
| task | planning + control 的 action | 目标下发后立即失败 |
| perception | 相机/激光通道 | 检测通道为空 |
| bridge | 各域通道 | RPC 超时或业务失败 |

依赖是数据依赖，不是启动依赖：control 可以先起，但没有 `/plan` 时它只是不输出。这种「沉默降级」
让顺序错误的代价从崩溃变成不工作，所以必须主动验证（见[运行验证](05_verification.md)）。

### 启动顺序与前提

文件头注释列出的前提有四类：

| 前提 | 具体要求 |
|---|---|
| PATH | `export PATH=$PWD/build/bin:$PATH`（安装后为 `<prefix>/bin`） |
| 环境 | `export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/system/launch` |
| 目录 | `mkdir -p data/maps`（localization 会写 `cartographer.pbstream`） |
| 配置 | `system/conf/{autonomy,monitor}.pb.txt`、`task/conf/*`、`audio/dag/audio.dag`、`bridge/conf/bridge.pb.txt` |

`AUTOLINK_LAUNCH_PATH` 是 `autolink launch` 的搜索根：用到的每个包的 `launch` 目录都要进这个路径，
否则 `autolink launch start autonomy.launch` 会报找不到文件。

### 数据流与接口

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

### 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `exception_handler` | launch 属性，字符串：`respawn` 或 `exit` | 子进程异常退出后的处置 | 数据源用 `respawn` 会掩盖状态不同步 |
| `respawn_limit` | launch 属性，整数 | 重启次数上限 | 过大时反复重启刷日志 |
| `process_name` | launch 属性，字符串 | 要启动的命令行 | 换后端/换配置只改这一行；改错则整段起不来 |
| `dag_conf` | launch 属性，路径 | DAG 文件（如 audio） | 与 `type=binary` 二选一，同时给时以 DAG 为准 |
| `AUTOLINK_LAUNCH_PATH` | 环境变量，路径 | launch 文件的搜索根 | 缺包路径时报找不到文件 |

### 使用指南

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

### 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `launch file not found` | `AUTOLINK_LAUNCH_PATH` 没含对应包 | 补路径再启动 |
| 某域反复重启后消失 | 启动期失败（配置/插件） | 看该域退出日志 |
| `/cmd_vel` 有两个写者 | 同时起了两份控制 | 只保留一份（见互斥表） |
| 任务卡在计算路径 | 只起了 `task` 没起 planning/control | 用 `task.launch` 而非单进程 |
| 定位没写地图文件 | `data/maps` 不存在 | `mkdir -p data/maps` |
| bridge 起不来 | 构建时 `BUILD_GRPC=OFF` | 用 `-DBUILD_GRPC=ON` 重编 |
| 仿真与回放同时跑 | 两者都占 L0 | 只保留一个 |

镜像构建在[安装章节](../01_Build/05_environment_docker.md)，本页只讲运行：挂载、共享内存、端口与路径。
四件事任一不对，容器里的程序都表现为「能起来但没数据」。

## 容器运行时

### 什么时候用容器

容器把「依赖」与「代码」分开，代价是四个边界要自己划：文件从哪来（挂载）、内核资源给多少
（`/dev/shm`、IPC）、外面能不能连进来（端口）、以及相对路径相对谁（工作目录）。这四条都不是
Docker 默认值能满足的，且错了之后报错点往往离原因很远。

| 场景 | 用脚本还是手写 | 理由 |
|---|---|---|
| 日常开发 | `docker/run_autonomy.py` | 平台与 profile 已固化，`/dev/shm` 与 IPC 默认对 |
| 一次性排查 | 手写 `docker run` | 参数可控，便于逐项验证 |
| CI | 脚本 + `--as-host-user` | 产物属主可控 |
| 多容器共存 | 必须 `--ipc=private` | 否则信号量串扰 |

### 两种起法

推荐用脚本，它把平台、profile 与容器参数一起处理：

```bash
python3 docker/run_autonomy.py --platform x86_64 --as-host-user
python3 docker/run_autonomy.py --platform nvidia --profile webrtc
python3 docker/run_autonomy.py --platform x86_64 --datasets /data/datasets --publish 5005:5005
```

等价的裸命令，用于逐项验证参数：

```bash
docker run --rm -it \\
  --ipc=private --shm-size=8g \\
  -v "$PWD":/workspace/autonomy \\
  -w /workspace/autonomy \\
  <image> bash
```

![容器的四条边界与对应参数，越界时的症状写在右侧](images/fig_runtime_bounds.png)

### 四个参数与后果

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--ipc` | docker flag，取 `private` | 独立 IPC 命名空间 | 误用 `shareable` 时与其他容器的信号量互相污染 |
| `--shm-size` | docker flag，取 `8g` | `/dev/shm` 上限 | 小于 8 GB 时大包通道块分配失败 |
| `-v` | docker flag，宿主路径:容器路径 | 容器看到宿主源码 | 不挂载时编译的是镜像内旧代码 |
| `-w` | docker flag，路径 | 工作目录，决定相对路径如何解析 | 设错时找不到 `conf` 与 `data` |

共享内存是自研通道的硬约束：容量上限约束「块大小 × 块数」之和。小于 8 GB 时，10 MiB 量级的
点云会失败，而报错不一定指向共享内存——所以进容器第一件事应当是核对容量：

```bash
df -h /dev/shm | tail -1     # 应等于 --shm-size
```

### 容器内启动

与宿主一致，只把路径换成容器内路径：

```bash
export PATH="/workspace/autonomy/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="/workspace/autonomy/autonomy/system/launch"
cd /workspace/autonomy && mkdir -p data/maps
autolink launch start autonomy.launch
```

三处容易漏：`build/release/bin` 而不是 `build/bin`（用预设构建时产物在预设目录下）；
`AUTOLINK_LAUNCH_PATH` 必须指向容器内路径；`data/maps` 要给定位写状态文件用。

### 路径对照

容器内外的同一文件有两个路径，混用是「改了没生效」的常见原因：

| 用途 | 宿主路径 | 容器内路径 |
|---|---|---|
| 源码 | `$PWD` | `/workspace/autonomy` |
| 构建产物 | `$PWD/build/release` | `/workspace/autonomy/build/release` |
| 配置 | `$PWD/autonomy/<域>/conf` | `/workspace/autonomy/autonomy/<域>/conf` |
| 地图 | `$PWD/data/maps` | `/workspace/autonomy/data/maps` |
| 数据集 | `--datasets` 指定 | 由脚本决定挂载点 |

容器里改源码不需要重建镜像（挂载生效），但**改了依赖或 CMake 配置要重建镜像**——它们不在挂载
范围内。

### 端口与监听地址

`--publish 5005:5005` 只解决「容器外能连到容器内 5005」。若容器内 `bridge.pb.txt` 的 `grpc.host`
仍是 `127.0.0.1`，映射出去依然连不上，因为服务端只监听回环。两处要一起改：

$$
\text{可达}=\text{端口映射}\ \wedge\ \text{监听地址}\ne\text{回环}
$$

```bash
grpcurl -plaintext localhost:5005 list
```

### 挂载与共享内存的对应

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[宿主源码 $PWD] -->|-v| B["/workspace/autonomy"]
  B --> C[容器内构建 build/release]
  C --> D[autolink launch start autonomy.launch]
  D --> E[bridge 监听 5005]
  E -->|--publish| F[宿主 5005]
  G[--datasets] --> B

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,E,F,G process
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 容器参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--shm-size` | docker 参数（size），64 MB（Docker 默认） | 共享内存 | 大包通道失败 |
| `--ipc` | docker 参数（string），`shareable` | IPC 命名空间 | 多容器串扰 |
| `-w` | docker 参数（path），`/` | 工作目录 | 相对路径找不到配置 |
| `--publish` | docker 参数（可重复），无 | 端口映射 | 平台连不上 |
| `--as-host-user` | flag，关 | 以宿主 UID 运行 | 产物归 root |

### 起容器的步骤

进容器后按四步自检，与[运行验证](05_verification.md)的四层验证对应：

```bash
df -h /dev/shm | tail -1                                   # 1 共享内存
ls build/release/bin | head                                 # 2 产物在预设目录
echo $AUTOLINK_LAUNCH_PATH                                  # 3 launch 路径
autolink node list                                          # 4 进程是否都在
```

四项都过再启动全栈。第 1、2 项错了，后面所有排错都会走弯路。

### 容器里起不来

| 现象 | 原因 | 处理 |
|---|---|---|
| 点云通道失败、小消息正常 | `/dev/shm` 不足 | `--shm-size=8g --ipc=private` |
| `autolink launch` 找不到文件 | 容器内路径写成宿主路径 | 用 `/workspace/autonomy/...` |
| `autolink.*` 命令不存在 | PATH 未含 `build/release/bin` | 显式 export，或用脚本挂载的来源 |
| 配置改了不生效 | 改的是宿主另一份拷贝 | 对照路径表确认是同一个文件 |
| 平台连不上 5005 | 只做了端口映射 | 同时改 `grpc.host` |
| 产物归 root | 未加 `--as-host-user` | 加上并重建容器 |
| 定位不写地图 | 容器内缺 `data/maps` | `mkdir -p data/maps` |
