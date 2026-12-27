# 运行概览与环境变量

运行只看两件事：谁在跑、它从哪读配置。前者是多进程栈的编排，后者是环境变量与配置文件的分工。

一套完整系统是九个进程、三条数据链和四个观测点：进程各管一段，三条链在规划处汇合，四个观测点
用来确认它真的在工作。后面所有运行问题都以这张图为基准。

## 运行概览

### 问题与适用场景

排障时最常见的失误是「不知道自己在看哪条链」。看到一个空通道，先要能说出它属于位姿链、障碍链还是
任务链——这决定了该去看定位、感知还是任务。本页就是给这件事提供一张对照图。

| 你在看 | 属于哪条链 | 上游是 |
|---|---|---|
| `/plan` 空 | 位姿链 + 障碍链的交点 | 定位 + 代价地图 |
| `/cmd_vel` 零速 | 控制环 | `/plan` |
| 目标被拒 | 任务链 | 定位就绪、地图可用 |
| 障碍通道空 | 障碍链 | 感知进程与相机/激光 |

### 九个进程

系统级启动文件按层次排列九个 `<module>`：

| 顺序 | 进程 | 职责 | 关键输出 |
|---|---|---|---|
| 1 | `autonomy.monitor` | 健康检查与看门狗 | 健康快照、`HazardLevel` |
| 2 | `autoloop.recorder` | 证据录制 | `.record` 文件 |
| 3 | `autonomy.localization` | SLAM 与位姿 | `map → odom`、地图、轨迹 |
| 4 | `audio` | 语音唤醒与播报 | 音频事件 |
| 5 | `autonomy.perception` | 检测、分割、障碍 | 检测结果、障碍点云 |
| 6 | `autonomy.control` | 轨迹跟随 | `/cmd_vel` |
| 7 | `autonomy.planning` | 全局与局部规划 | `/plan`、`/global_costmap` |
| 8 | `autonomy.task` | 任务编排与行为树 | 任务状态、目标 |
| 9 | `autonomy.bridge` | 对外接口 | gRPC `:5005` |

顺序不是任意排列：监控先起是为了在它保护下启动其余进程；定位先于规划因为规划需要位姿。控制排在
规划之前不影响正确性——控制先起时只是没有轨迹可跟，会一直输出零速。

### 三条主链

![三条主链在规划处汇合](images/fig_three_chains.png)

| 链 | 路径 | 断了会怎样 |
|---|---|---|
| 位姿链 | localization → 位姿/地图 → planning → control | 有目标但无轨迹 |
| 障碍链 | perception → 代价地图 → planning | 路径穿过障碍（膨胀层缺数据） |
| 任务链 | task → 目标 → planning → 状态回写 | 目标到不了规划，或状态不回写 |

三条链在**规划**处汇合，所以规划是所有问题的交点：位姿链断、障碍链断、任务链断，最终都表现为
「`/plan` 没有输出」或「`/plan` 不对」。这就是为什么排障总要先看 `/plan`。

### 每个模块的四个属性

启动文件里每个 `<module>` 声明四个属性，它们直接决定运行期行为：

| 属性 | 取值 | 作用 |
|---|---|---|
| 装载方式 | `type=binary` 或 `<dag_conf>` | 可执行进程，或进程内的节点图 |
| `process_name` | 命令行字符串 | 可执行名加参数 |
| `exception_handler` | `respawn` 或 `exit` | 崩溃后是否重启 |
| `respawn_limit` | 整数（系统栈统一为 3） | 连续重启次数上限 |

第三、四项是有意义的保护：配置错误时进程会立即崩溃，若无限重启会形成日志风暴并掩盖根因；停在
上限状态反而更容易定位。唯一用 `exit` 的是 `sim_fullstack.launch` 里的 `autosim`——它是 L0 数据源，
重启后状态与上层不同步。

### 两种装载方式

| 方式 | 声明 | 例子 | 通信 |
|---|---|---|---|
| 二进制 | `<type>binary</type>` + `process_name` | planning、control | 跨进程通道 |
| 节点图 | `<dag_conf>` 指向 DAG 文件 | audio | 图内节点直接互联 |

图模式把多个小节点放进一个进程，省去跨进程开销；二进制作业让单个域可以独立重启、独立限资源。
选择依据是「这个域需不需要单独重启」。

### 四个观测点

| 观测点 | 命令 | 看什么 |
|---|---|---|
| 进程 | `autolink node list` | 哪些进程已加入拓扑 |
| 通道 | `autolink channel list -v` / `channel info <ch>` | 有哪些流、谁在发谁在收 |
| 频率 | `autolink channel hz <ch>` | 是否按时到达 |
| 自检 | `autolink doctor` | 环境变量、通道数、节点数 |

四个观测点按依赖顺序用：进程在、通道有、频率对、拓扑一致。`doctor` 的输出是三段：`Environment`
（`AUTOLINK_DOMAIN_ID`、`AUTOLINK_IP`）、`Topology`（`channels=` / `nodes=` 计数）、`Summary`（含一条
提示：用共享内存时 `AUTOLINK_IP` 应当是真实网卡地址）。

### 最小与完整部署

| 部署 | 包含 | 适合 |
|---|---|---|
| 最小 | 定位 + 规划 + 控制 + 任务 | 单机导航验证 |
| 完整 | 增加监控、感知、音频、桥接、录制 | 交付与联调 |
| 仿真 | 完整 + 仿真后端 | 无硬件验证 |

最小部署省掉的是可观测性与对外接口，不影响导航本身。交付时再加回，便于区分「算法问题」与
「集成问题」。

### 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  L[localization] -->|位姿 / map| P[planning]
  C[perception] -->|障碍 / 代价| P
  T[task] -->|目标| P
  P -->|/plan| K[control]
  K -->|/cmd_vel| D[驱动或仿真]
  P -.->|状态| T

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class L,P,C,T,K process
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 规模

| 项 | 系统栈取值 | 说明 |
|---|---|---|
| 进程数 | 9 | 见进程表 |
| `exception_handler` | `respawn` | 仿真后端例外为 `exit` |
| `respawn_limit` | 3 | 同一模块统一 |
| 启动到就绪 | 亚秒级（板端实测） | 见[板端资源基线](07_board.md) |

### 使用指南

先看拓扑，再看链：

```bash
autolink node list
autolink doctor
autolink channel info /plan
autolink channel hz /plan
```

`/plan` 有条目但没频率，说明规划被请求过却失败；完全没有条目，说明没有任何规划请求到达——这两种
情况的排查方向完全不同。

### 失败模式

| 现象 | 属于 | 处理 |
|---|---|---|
| 九个进程只出现七个 | 进程层 | 看缺的两个域的启动日志 |
| 同名节点两个 | 进程层 | 停了重复的启动文件 |
| `/plan` 无条目 | 任务链 | 检查 `/goal_pose` 是否被任务层订阅 |
| `/plan` 有条目无频率 | 位姿链或障碍链 | 查 `/global_costmap` 与定位 |
| `/cmd_vel` 零速 | 控制环 | 查控制器插件与路径有效期 |

运行期行为由一组环境变量决定，但它们**不是同一类东西**：有的决定命令能否被找到，有的决定配置读
哪一份，有的只是不改配置文件就能调的旋钮。混在一起看，会出现「设了一个变量以为改配置、其实没任何
人读它」的情况。本页按「谁读它」分组。

## 环境变量

### 什么时候要改环境变量

同一份二进制要在源码树、安装树、容器、板端四种位置运行，配置与产物的路径都不同。环境变量是唯一的
跨位置接口，代价是隐式：设错不报错，只是读到别的东西。因此每个变量都要能回答两件事——谁读它、
缺了会怎样。

| 场景 | 关键变量 |
|---|---|
| 源码树开发 | `PATH`、`AUTOLINK_LAUNCH_PATH`、`AUTONOMY_PATH` |
| 安装后部署 | 由 `setup.bash` 导出，一般不需要手设 |
| 现场换配置 | `AUTONOMY_CONFIG_DIR` 或 `AUTONOMY_CONF_PATH` |
| 无 GPU 板端 | `AUTONOMY_PERCEPTION_ONNX_EP=cpu` |
| 大包通道 | `AUTOLINK_SHM_MAX_MSG_SIZE` |

### 四组变量

![环境变量按用途分组，每组决定一类可见性](images/fig_env_groups.png)

### 可见性：命令与插件能否被找到

| 变量 | 读取方 | 缺了会怎样 |
|---|---|---|
| `PATH` | shell | `autolink launch`、`autonomy.*` 命令不存在 |
| `AUTOLINK_LAUNCH_PATH` | `autolink launch` | 只写文件名启动时找不到 XML |
| `AUTOLINK_LIB_PATH` | 插件/库搜索 | 外部 `.so` 插件加载失败 |
| `AUTONOMY_PREFIX` | 少数示例工具（如 grid_map demo） | 示例找不到资源 |

`AUTOLINK_LAUNCH_PATH` 是冒号分隔的搜索根：用到的每个包的 `launch` 目录都要进去，否则启动时
只会报 `launch file not found`，不会告诉你去哪找。

### 定位：配置与产物读哪一份

| 变量 | 读取方 | 作用 |
|---|---|---|
| `AUTONOMY_PATH` | `common/conf_loader.hpp` 的 `AutonomyWorkRoot()` | 五道闸最后一段的第一顺位根 |
| `AUTONOMY_CONF_PATH` | 同上（第 1、3 道闸） | 冒号分隔的搜索根列表 |
| `AUTONOMY_CONFIG_DIR` | 同上（第 2 道闸） | 显式用户配置根，默认 `~/.autonomy/config` |
| `AUTONOMY_DEV_DIR` | cartographer 的 `node_utils` | 开发期工作区路径解析 |

前三个的查找顺序见[配置管线](../03_autonomy/common/04_configuration.md)。这里只强调一条：`AUTONOMY_PATH`
设了之后，`share/autonomy/<模块>/conf/` 就从它下面找；不设则退到可执行文件的安装前缀，再退到编译期
写入的目录。

### 数据与日志

| 变量 | 读取方 | 默认 |
|---|---|---|
| `AUTONOMY_DATASETS` | `localization/scripts/download_datasets.py` 等 | 回退 `/data` |
| `AUTONOMY_LOG_ROOT` | `system/logging/event_bundler.cpp` | 运行时根 |
| `GLOG_log_dir` | glog 自身 | 默认日志目录 |

### 运行时旋钮：不改配置文件就能调

| 变量 | 默认 | 作用 |
|---|---|---|
| `AUTOLINK_SHM_MAX_MSG_SIZE` | 64 MiB | 共享内存单条消息上限 |
| `AUTOLINK_PENDING_QUEUE_SIZE` | 由读者配置决定 | 录制/桥接的待处理队列深度 |
| `AUTONOMY_PERCEPTION_ONNX_EP` | 由模型会话决定 | 推理后端：只接受 `cpu` 或 `cuda` |
| `AUTONOMY_HEALTH_SNAPSHOT_PATH` | `$XDG_RUNTIME_DIR/autonomy/health_snapshot.pb`，无则 `~/.autonomy/runtime/` | 健康快照落盘路径 |
| `AUTONOMY_SAFETY_LATCH_PATH` | 运行时根下的 `safety_latch` | 安全锁存文件 |
| `AUTOLINK_TOPOLOGY_BACKEND` | 按构建决定 | 拓扑发现后端（选 `rtps` 需装相应组件） |

这一组是「运维旋钮」，改完只需重启进程，不必重编。但注意 `AUTONOMY_PERCEPTION_ONNX_EP` 的取值是
**白名单**：传 `cuda0` 之类的写法会直接失败并报 `must be cpu or cuda`，而不是静默回退。

### 两组容易混淆的变量

| 容易混的 | 真实作用 | 不是什么 |
|---|---|---|
| `AUTONOMY_SETUP_ROS` | 环境脚本是否顺带 source `/opt/ros/*/setup.bash` | 不是运行期开关；不设也不会让 ROS 桥接失效 |
| `AUTONOMY_SETUP_QUIET` | 环境脚本是否打印摘要 | 同上，与进程日志级别无关 |
| `AUTONOMY_ROOT` / `AUTONOMY_BUILD_DIR` / `AUTONOMY_SETUP_LAYOUT` | `setup_environment.bash` 自己导出的变量 | 不要手设，手设会与脚本的布局判定打架 |

前两个只在 source 脚本那一刻被读一次；后三个是脚本输出，不是输入（`AUTONOMY_BUILD_DIR` 例外，
它可以在 source 之前预设以指向预设目录）。

$$
\text{脚本输入}:\ \{\text{BUILD\_DIR},\ \text{INSTALL\_PREFIX},\ \text{CONFIG\_DIR},\ \text{SETUP\_QUIET},\ \text{SETUP\_ROS}\}
$$

### 变量从哪读到

配置路径只有一个入口：`setup_environment.bash` 导出布局，或由 shell 手设同名变量；二者都汇入 `conf_loader` 的五道闸，最终决定各域进程读哪份 `pb.txt`。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["setup_environment.bash"] -->|导出布局根| B["AUTONOMY_PATH / ROOT / BUILD_DIR"]
  C["shell 手设"] -->|覆盖同名变量| B
  B --> D["conf_loader 五道闸"]
  D --> E["各域进程读取 pb.txt"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,D process
  class B,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

另外三个旋钮不经 `conf_loader`，由各自的消费者直接读取：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  F["AUTOLINK_LAUNCH_PATH"] --> G["autolink launch：定位 XML"]
  H["AUTOLINK_SHM_MAX_MSG_SIZE"] --> I["共享内存分配器：单条上限"]
  J["AUTONOMY_PERCEPTION_ONNX_EP"] --> K["ONNX 会话：cpu / cuda"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class I failure
  class F,G,H,J,K external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 参数

| 变量 | 类型 | 默认 | 调错的后果 |
|---|---|---|---|
| `AUTONOMY_PATH` | 路径 | 安装前缀 → 编译期目录 | 读不到配置，日志 `conf not found` |
| `AUTONOMY_CONFIG_DIR` | 路径 | `~/.autonomy/config` | 与 `CONF_PATH` 混用会少一层 `conf/` |
| `AUTOLINK_LAUNCH_PATH` | 冒号分隔 | 无 | `launch file not found` |
| `AUTOLINK_SHM_MAX_MSG_SIZE` | 字节数 | 64 MiB | 设小后大点云写不进去 |
| `AUTONOMY_PERCEPTION_ONNX_EP` | `cpu` / `cuda` | 构建默认 | 传其它值直接失败 |
| `AUTONOMY_HEALTH_SNAPSHOT_PATH` | 路径 | 运行时根 | 桥接读不到健康快照 |

### 设置与验证

最小可用设置（源码树）：

```bash
export PATH="$PWD/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="$PWD/autonomy/system/launch"
export AUTONOMY_PATH="$PWD"
```

安装后只需一行，其余由脚本导出：

```bash
source /opt/autonomy/share/autonomy/setup.bash
```

确认某个变量到底有没有被读，看行为而不是看 echo：

```bash
autonomy.planning --conf=planner.pb.txt 2>&1 | grep 'load conf'   # 验证 AUTONOMY_PATH
autolink launch start autonomy.launch --help >/dev/null || echo 'check AUTOLINK_LAUNCH_PATH'
```

第一行打印的路径就是五道闸的最终结果，比猜环境变量可靠。

### 变量错的表现

| 现象 | 原因 | 处理 |
|---|---|---|
| `conf not found` | `AUTONOMY_PATH` / `CONF_PATH` 都没命中 | 用绝对路径 `--conf=` 定位，再补变量 |
| launch 找不到文件 | `AUTOLINK_LAUNCH_PATH` 少了某个包 | 追加该包的 `launch` 目录 |
| 设了变量没效果 | 该变量没有被任何代码读取 | 按本页表格核对读取方 |
| 用户目录覆盖现场配置 | 同时设了 `CONFIG_DIR` 又留下 `~/.autonomy` | 二者互斥，保留一个 |
| 推理后端切换失败 | `AUTONOMY_PERCEPTION_ONNX_EP` 非法值 | 只用 `cpu` 或 `cuda` |
| 大包通道写入失败 | `AUTOLINK_SHM_MAX_MSG_SIZE` 小于负载 | 提高该值，同时确认 `/dev/shm` 足够 |
