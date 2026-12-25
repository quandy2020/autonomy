# 框架架构

域进程从 `main` 第一行到开始服务有六个阶段。顺序按 `planning_main.cpp`、`control_main.cpp`、
`task_main.cpp` 的共同写法展开：每一步读什么、写什么、失败时进程是退出还是继续。

## 问题与适用场景

域进程有五个硬依赖：命令行参数、通信基础设施、模块配置、坐标变换、业务对象。顺序不能乱——
没有 `autolink::Init` 就没有节点，没有配置就构造不出 Server。但「失败就退出」并不适用于全部阶段：
TF 起不来时进程应当继续，否则一个晚起的上游会让整条链路都起不来。

| 场景 | 结论 | 理由 |
|---|---|---|
| 新增一个域 | 复刻这六个阶段 | 顺序与容错策略都经过验证 |
| 只想改行为 | 改 `*.pb.txt` | 不动 main |
| 想换插件实现 | 改配置 + 重启 | 注册表构造后不可变 |
| 想在启动前自检 | `LoadModuleConf` 之后加检查 | 此时配置已可用、副作用未发生 |

## 六个阶段

![启动阶段与失败痕迹](images/fig_startup_trace.png)

| 阶段 | 代码 | 读 | 写 | 失败行为 |
|---|---|---|---|---|
| 1 CLI | `BindCommonOptions` + `ParseOrExit` | `argv` | 五个全局 flag | 打印 usage 后 `std::_Exit` |
| 2 通信 | `autolink::Init(argv[0])` | 可执行名 | 节点基础设施、glog | 返回 false → `EXIT_FAILURE` |
| 3 配置 | `LoadModuleConf(module, file, &opts)` | `*.pb.txt` | Options proto | 打印 `conf not found` → 退出 |
| 4 变换 | `InitTransformStack` + `AutolinkTfListener` | 外参 YAML | `Buffer` 静态变换 | **仅告警**，继续 |
| 5 装配 | `std::make_shared<PlannerServer>(opts)` | Options | 插件、通道、action/service | 构造失败 → 退出 |
| 6 运行 | `autolink::WaitForShutdown()` | — | — | 阻塞直到收到信号 |

有两个细节值得单独记住。

第一，`ParseOrExit` 用的是 `std::_Exit`，不是 `exit`：

```cpp
inline void ParseOrExit(CLI::App& app, int argc, char** argv) {
    try { app.parse(argc, argv); }
    catch (const CLI::ParseError& e) { std::_Exit(app.exit(e)); }
}
```

`std::_Exit` 不执行析构、不刷新 `iostream` 缓冲、不调用 `atexit`。所以参数写错时看不到任何
「关闭日志」类的收尾输出——这不是程序崩了，是设计如此。

第二，日志设施在**第 2 阶段**才初始化。`autolink::Init` 内部只调一次 `google::InitGoogleLogging`，
并把 ERROR/WARNING/FATAL 的目的地设为空字符串（即 stderr）：

$$
\text{log\_ready}\iff \texttt{autolink::Init}\ \text{已返回 true}
$$

这意味着第 1 阶段的代码不能打 glog 日志——那时日志还没初始化。因此 CLI 层的错误一律走
「打印帮助 + 退出」，而不是 `LOG(ERROR)`。

## 命令行层

`BindCommonOptions` 只注册五个 flag，全部是进程级的：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--conf` | string，空 | 模块配置文件名（相对 `autonomy/<module>/conf/`）或绝对路径 | 文件名写错时启动即加载失败 |
| `--conf_module` | string，`system` | `--conf` 只给文件名时用它拼模块路径 | 写错会拼出不存在的路径 |
| `--configuration_directory` | string，空 | Cartographer/Lua 配置目录（历史选项） | 非 localization 进程填了也没人读 |
| `--configuration_basename` | string，空 | Cartographer/Lua 配置文件名（历史选项） | 同上 |
| `-v, --verbose` | flag，false | 声明为「打印版本信息」 | 当前无读取方，打开也不会打印 |

后两项只对 localization 的 Lua 配置有意义，其它模块不读。这也是为什么在 planning 上给它们传值
不会有任何效果——不是被忽略，是没人读。

`-v/--verbose` 还有一处工程现状：`FLAGS_verbose` 被声明并绑定，但全仓库没有任何地方读取它，
所以当前版本里这个开关是空操作。要看详细日志应当用 glog 自己的环境变量（如 `GLOG_v`），而不是
指望它。

## 配置与变换

第 3 阶段走[配置管线](04_configuration.md)的五道闸；第 4 阶段分两个子步：

| 子步 | 代码 | 失败处理 |
|---|---|---|
| 静态外参 | `InitTransformStack()` | 外参文件为空则整段跳过，返回 `nullptr` |
| 动态监听 | `AutolinkTfListener::Start(node)` | 失败只打 warning，`listener.reset()` 后继续 |

`planning_main` 里这段的顺序是先 `Buffer::Instance()->Init()`，再读外参写静态变换，最后起
listener。三步都能缺，但缺了之后的表现不同：

| 缺什么 | 现象 |
|---|---|
| 缺静态外参 | 传感器外参查不到，位姿看起来对但差一个安装偏移 |
| 缺 listener | `map → base_link` 可能拿不到，规划失败但进程健康 |
| 缺 Buffer 初始化 | 后续所有查询返回空 |

## 装配与运行

第 5 阶段是唯一「重」的一步：插件实例、通道写者、action/service 全在构造函数里建好。构造失败
说明配置引用了不存在的插件，或代价地图图层装不上。

第 6 阶段 `WaitForShutdown()` 之前，进程不主动做任何事——所有行为由输入驱动。退出时的释放顺序
与构造相反：

```text
planner.reset()        // 先停 Server（其回调可能正在查 TF）
tf_listener->Stop()
static_tf.reset()
```

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[argv] --> B[ParseOrExit]
  B -->|错| Z[std::_Exit + usage]
  B --> C[autolink::Init]
  C -->|false| Z2[EXIT_FAILURE]
  C --> D[LoadModuleConf]
  D -->|未找到| Z3[conf not found]
  D --> E[Buffer::Init + 静态外参]
  E --> F[AutolinkTfListener]
  F -->|失败| W[warning，继续]
  F --> G[new PlannerServer]
  W --> G
  G --> H[WaitForShutdown]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,Z,Z2,D,Z3,E,W,G process
  class H data
  class C,F external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

五个公共 flag 的类型与默认值见[框架概览](01_overview.md)的参数表，这里只列本页独有的两项：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `GLOG_v` | 环境变量，未设时 0 | 日志详细度；`--v` 是同一项的 flag 写法 | 过低时看不到 `load conf:` 那一行，无法确认读了哪份配置 |
| `extrinsic_file` | string，默认空（`transform_options.proto`） | 静态外参文件 | 为空时不注入静态 TF，`map→base_link` 可能查不到 |

## 使用指南

按阶段自检，四步覆盖启动全过程：

```bash
./autonomy.planning --help | head -5                 # 1 CLI 可用
GLOG_v=1 ./autonomy.planning --conf=planner.pb.txt 2>&1 | grep 'load conf'   # 2/3 日志与配置
./autonomy.planning --conf=/nonexistent.pb.txt        # 验证失败路径
```

第二条命令能同时确认两件事：日志设施已就绪，以及实际读了哪份配置。三条都通过但服务不可用时，
问题在第 5 阶段，看构造期日志。

## 失败模式

| 现象 | 阶段 | 处理 |
|---|---|---|
| 打印 usage 就退出，无其它输出 | 1 | 参数拼错；`std::_Exit` 不做收尾 |
| 完全没有日志 | 1→2 | 日志在第 2 阶段才初始化 |
| `conf not found: module=… file=…` | 3 | 用绝对路径或设 `AUTONOMY_PATH` |
| 解析错误带行号 | 3 | 按 proto 改字段名/类型 |
| `map←base_link may be unavailable` | 4 | 进程能跑，查定位与静态外参 |
| `plugin of class X not found` | 5 | 查 `*_plugins` 与 `plugin_lib_names` |
| 进程在但请求全失败 | 5→6 | 查 `/map`、代价地图等上游 |
| 退出时崩溃 | 6 | 保持「先 Server 后 listener」的释放顺序 |

## 小结

六个阶段里只有第 4 阶段是容错的，其余失败即退出。两处容易误判：参数错误走 `std::_Exit`，
所以没有任何收尾输出；日志在第 2 阶段才就绪，第 1 阶段不能打 glog。`-v/--verbose` 目前是空操作，
看详细日志用 `GLOG_v`。

## 延伸阅读

- 五道配置查找：[配置管线](04_configuration.md)
- 各 Server 的接口面：[模块 Server](05_module_servers.md)
- 插件如何被装配：[插件系统](06_plugin_system.md)
- 框架整体分层：[框架概览](01_overview.md)
