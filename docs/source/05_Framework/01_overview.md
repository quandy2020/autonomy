# 框架概览

框架目标只有一个：让每个域进程用同一套骨架装配起来，算法只作为插件填进去。本页给出五层划分、
每层的真实文件、以及一条「依赖只向下」的约束，便于在看到 `autonomy.planning` 这类进程时立刻
知道它由哪几块拼成。

## 问题与适用场景

九个域进程如果各写一套启动逻辑，改一处参数就要改九遍；如果全部塞进一个进程，又失去了按域重启
的能力。框架的做法是「共享骨架 + 独立进程」：骨架统一在 `autonomy/common` 与 `autolink`，进程
按域拆开，域间只经通道通信。

| 场景 | 结论 | 理由 |
|---|---|---|
| 新增一个算法域 | 复用骨架，只写 Server 与插件 | 六个阶段不用重写 |
| 只换算法 | 只动插件层 | Server 不需重编 |
| 需要独立重启某域 | 天然支持 | 每域一个进程 |
| 需要跨域共享内存状态 | 不支持 | 只经通道传消息 |

## 五层划分

![框架分层与关键文件](images/fig_framework_layers.png)

| 层 | 关键内容 | 谁依赖它 |
|---|---|---|
| 公共工具 | `cli_options`、`conf_loader`、`logging`、`time`、`endian` | 所有层 |
| 基础设施 | `autolink::Init`、`class_loader`、`plugin_manager` | Server 层 |
| 适配层 | `transform::Buffer`、`AutolinkTfListener`、通道读写 | Server 与插件 |
| Server 层 | 各域 `<Domain>Server` | 进程 main |
| 插件层 | planner、controller、costmap layer、行为树节点 | 由 Server 装配 |

依赖只向下：插件不知道 Server 存在，Server 不认识任何具体算法。这条约束是「换算法不改服务器」
能成立的前提。

## 公共工具里的四件东西

| 文件 | 提供 | 一处易错点 |
|---|---|---|
| `common/cli_options.hpp` | 五个进程级 flag 与 `ParseOrExit` | 解析失败走 `std::_Exit`，无收尾输出 |
| `common/conf_loader.hpp` | `LoadModuleConf`、`ResolveModuleConfPath` | 五道闸，先命中者生效 |
| `common/logging.hpp` | glog 封装（`AINFO`/`AWARN`/`AERROR`） | 首次初始化在 `autolink::Init` |
| `common/time.hpp` | `common::Time`（100 ns tick，UTS 纪元） | 与 proto 的 Unix 纪元差 719162 天 |

后两项是最容易在跨模块协作中出错的：日志没初始化就打不出东西，时间基没换算会让所有「消息年龄」
计算失效。细节见[消息集成](07_commsgs_integration.md)。

上表是 `common/` 根下的**头文件**；子目录（`math`、`observation`、`navigation` 等）另有十六个，
其中八个真在链路里、五个零引用，另有一个靠 include 重定向间接在用；清单与统计口径见
[共享组件清单](14_shared_inventory.md)。

## 两个核心抽象

| 抽象 | 负责 | 不负责 |
|---|---|---|
| Server | 读 Options、加载插件、建通道、暴露 action/service、持有代价地图 | 具体算法 |
| 插件 | 实现算法接口，接收输入返回输出 | 配置解析、通道创建 |

Server 与插件之间只有两件事：注册表（谁可用）与实例（用哪个）。`PlannerServer` 的注册表在构造
后不可变，`GetPlanner(id)` 返回的是共享实例而不是新建——这保证导航与探索看到同一份图。

## 装配顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["CLI11 App + BindCommonOptions<br/>解析 --conf 等"] --> B["ParseOrExit：失败即 std::_Exit"]
  B --> C["autolink::Init：节点基础设施 + glog"]
  C --> D["LoadModuleConf：五道闸找到并解析 pb.txt"]
  D --> E["InitTransformStack（可选）：静态外参 → Buffer"]
  E --> F["AutolinkTfListener::Start：失败只告警"]
  F --> G["域 Server 装配插件"]
  G --> H["WaitForShutdown"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,E,G process
  class D,H data
  class B,F failure
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

与某些文档里「先解析配置再接通信」的顺序不同，真实代码是**先 `autolink::Init` 再读配置**：
因为 `LoadModuleConf` 的成功日志要经 glog 输出，而 glog 在第 2 步已初始化。顺序错了会看不到
`load conf:` 那行。

## 扩展点

| 想扩展 | 位置 | 需要重编什么 |
|---|---|---|
| 新算法 | `autonomy/<域>/<子目录>` + 注册宏 | 该域库 |
| 新域 | 新增 `<Domain>Server` 与 main | 该域可执行文件 |
| 新消息 | `automsgs/proto` | automsgs + 所有依赖方 |
| 新配置项 | 该域 `proto/*.proto` | 该域 + 配置 |

四类扩展的影响面依次扩大。新增配置项最容易低估：`*.proto` 改了要重新生成，而配置文本也要同步，
否则会得到「字段未知」的解析错误。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[main] --> B[公共工具]
  B --> C[autolink::Init]
  C --> D[LoadModuleConf]
  D --> E[Server]
  E --> F[插件实例]
  F -->|通道| G[其它域进程]
  E -->|action/service| H[任务层 / 桥接]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,D,E,F,G,H process
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

跨进程只有一条路：通道。没有任何域直接持有另一个域的对象，因此按域重启不会牵连别人——这也是
「每域一个 main」的代价换来的一致性。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--conf` | string，空 | 模块配置文件名或绝对路径 | 填错文件名时启动即加载失败 |
| `--conf_module` | string，`system` | 模块名，用于拼默认路径 | 写错会拼出不存在的路径，等同加载失败 |
| `--configuration_directory` / `--configuration_basename` | string，空 | 仅 localization 的 Lua 配置使用 | 留空时该域的 Lua 配置不生效 |
| `-v, --verbose` | flag，false | 声明为打印版本信息 | 当前无读取方，打开也不会打印 |

## 使用指南

判断一个进程属于哪一层、问题出在哪一层，看日志第一行就知道：

```text
I... autonomy.bridge ...          基础设施已就绪（glog 在跑）
I... load conf: /path/…pb.txt     配置命中（打印真实路径）
I... planner_server: plugins=[…]  Server 装配完成
```

三条都在，说明前五个阶段都过了；此时功能异常应当去查第 6 阶段的运行期（输入、上游、时序）。

## 失败模式

| 现象 | 层 | 处理 |
|---|---|---|
| 无任何日志 | 公共工具 / 基础设施 | 检查是否在 `autolink::Init` 之前退出 |
| `load conf:` 路径不对 | 公共工具 | 见[配置管线](04_configuration.md) |
| `plugins=[…]` 里没有目标插件 | Server | 查 `*.pb.txt` 的插件列表 |
| 插件在列表但行为不对 | 插件 | 查该插件自己的参数 |
| 跨域数据不通 | 适配层 | 查通道名与 `channel info` |
| 时间戳离谱 | 公共工具 | 检查 UTS 偏移换算 |

## 小结

五层划分的关键是「依赖只向下」：公共工具与基础设施被所有层依赖，插件层只依赖接口。装配顺序
为 CLI → `autolink::Init` → 配置 → 变换 → Server → 运行，其中只有变换阶段容错。跨进程只有
通道一条路径。

## 延伸阅读

- 六阶段与失败痕迹：[框架架构](03_architecture.md)
- 五道配置查找：[配置管线](04_configuration.md)
- Server 与插件分工：[模块 Server](05_module_servers.md)、[插件系统](06_plugin_system.md)
- 与主流框架的取舍：[框架综述](16_survey.md)

接下来读：[快速开始](02_quickstart.md)。
