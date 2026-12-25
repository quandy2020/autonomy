# 环境变量

运行期行为由一组环境变量决定，但它们**不是同一类东西**：有的决定命令能否被找到，有的决定配置读
哪一份，有的只是不改配置文件就能调的旋钮。混在一起看，会出现「设了一个变量以为改配置、其实没任何
人读它」的情况。本页按「谁读它」分组。

## 问题与适用场景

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

## 四组变量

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

前三个的查找顺序见[配置管线](../05_Framework/04_configuration.md)。这里只强调一条：`AUTONOMY_PATH`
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

## 两组容易混淆的变量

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

## 数据流与接口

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

## 参数

| 变量 | 类型 | 默认 | 调错的后果 |
|---|---|---|---|
| `AUTONOMY_PATH` | 路径 | 安装前缀 → 编译期目录 | 读不到配置，日志 `conf not found` |
| `AUTONOMY_CONFIG_DIR` | 路径 | `~/.autonomy/config` | 与 `CONF_PATH` 混用会少一层 `conf/` |
| `AUTOLINK_LAUNCH_PATH` | 冒号分隔 | 无 | `launch file not found` |
| `AUTOLINK_SHM_MAX_MSG_SIZE` | 字节数 | 64 MiB | 设小后大点云写不进去 |
| `AUTONOMY_PERCEPTION_ONNX_EP` | `cpu` / `cuda` | 构建默认 | 传其它值直接失败 |
| `AUTONOMY_HEALTH_SNAPSHOT_PATH` | 路径 | 运行时根 | 桥接读不到健康快照 |

## 使用指南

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

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `conf not found` | `AUTONOMY_PATH` / `CONF_PATH` 都没命中 | 用绝对路径 `--conf=` 定位，再补变量 |
| launch 找不到文件 | `AUTOLINK_LAUNCH_PATH` 少了某个包 | 追加该包的 `launch` 目录 |
| 设了变量没效果 | 该变量没有被任何代码读取 | 按本页表格核对读取方 |
| 用户目录覆盖现场配置 | 同时设了 `CONFIG_DIR` 又留下 `~/.autonomy` | 二者互斥，保留一个 |
| 推理后端切换失败 | `AUTONOMY_PERCEPTION_ONNX_EP` 非法值 | 只用 `cpu` 或 `cuda` |
| 大包通道写入失败 | `AUTOLINK_SHM_MAX_MSG_SIZE` 小于负载 | 提高该值，同时确认 `/dev/shm` 足够 |

## 小结

四组变量各管一件事：可见性（`PATH`、`AUTOLINK_LAUNCH_PATH`）、定位（`AUTONOMY_PATH` 与两个
搜索根）、数据与日志、运行时旋钮。`AUTONOMY_SETUP_ROS`/`SETUP_QUIET` 只在 source 脚本时生效，
不是运行期开关。判断用了哪个配置，看 `load conf:` 那行日志，不看环境变量。

## 延伸阅读

- 五道配置查找：[配置管线](../05_Framework/04_configuration.md)
- 布局与四个导出变量：[环境配置](../02_Installation/07_environment.md)
- 多进程启动：[多进程栈](03_autonomy_process.md)
- 通道与共享内存上限：[通道](../03_Communication/03_channel.md)

接下来读：[容器运行时](05_docker_runtime.md)。
