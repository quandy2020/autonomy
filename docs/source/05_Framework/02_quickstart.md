# 快速开始

目标：单独启动一个域进程，用显式配置路径跑通，确认它读到了你指定的文件。这是调试框架
问题最快的路径——不涉及整栈，只涉及一个进程。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 已编译出目标域的可执行文件 | 每个域一个 main，名字形如 `autonomy.planning` |
| 知道要起的是哪个域 | 起错域时日志看着正常，但通道上没有你要的数据 |
| 配置文件在 `autonomy/<module>/conf/` 下 | `--conf` 只给 basename 时就是在这里找 |

## 单独启动

```bash
export PATH="$PWD/build/release/bin:$PATH"
autonomy.planning --conf=autonomy/planning/conf/planner.pb.txt
```

`--conf` 接受相对或绝对路径。相对路径以工作目录为基准，因此必须在仓库根执行，或改用
绝对路径。

## 三个常用参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--conf` | string，空 | 配置文件：basename 或绝对路径，留空走进程默认 | basename 写错时加载失败；绝对路径写错时同样失败 |
| `--conf_module` | string，`system` | `--conf` 只给 basename 时，用它拼 `autonomy/<module>/conf/` | 模块名错时拼出不存在的路径 |
| `--help` | flag | 打印该进程真实支持的参数 | 无副作用 |

`--help` 由命令行解析器生成，列出的是该进程真实支持的参数，不是文档抄写。排查「参数不
生效」时，第一步是 `--help` 确认参数名。

:::{warning}
**`--verbose` 目前不起作用。** 它在 `autonomy/common/cli_options.cpp` 里定义，帮助文本写的是“Show autonomy version info”，但全仓库没有任何代码读取这个标志。
所以它既不会打印版本，也不会提高日志级别。要看更细的日志，用 glog 的环境变量：`GLOG_v` 调 VLOG 级别，
`GLOG_minloglevel` 调最低输出级别，`GLOG_logtostderr` 决定是否同时写屏幕。
:::

## 期望输出

![单域进程的五个日志锚点](images/fig_single_domain.png)

五条按顺序出现，每一条对应一件已完成的事；哪一条断了，问题就停在那层。右栏是三个参数的真实
行为——第三个（`--verbose`）只被解析、没有效果。


健康的启动会在日志里依次出现：

1. 命令行解析结果（含实际使用的配置文件路径）。
2. 配置解析成功，参数生效。
3. 变换栈初始化（若该域使用）。
4. 服务器构造完成。
5. 通道创建与拓扑加入。

第一条最关键：它明确告诉你读了哪个文件。没有这一条，后面的结论都不可信。

## 验证配置生效

改一个可见的参数，再启动一次，观察日志中的值是否变化。例如规划器的插件名或控制频率。

```bash
GLOG_v=2 GLOG_alsologtostderr=1 autonomy.control --conf=<file> 2>&1 | head -30
```

若改动的值没有出现在日志里，说明读的是另一个文件，回到配置管线页核对查找顺序。

## 只起一个域的限制

单域进程可以启动，但不会有完整行为：规划没有位姿就不生成路径，控制没有轨迹就输出零速。
这是数据依赖，不是启动错误。

| 单起 | 能验证 | 不能验证 |
|---|---|---|
| 规划 | 配置解析、插件加载、地图读取 | 闭环导航 |
| 控制 | 参数生效、插件加载 | 跟随效果 |
| 定位 | 传感器接入、地图加载 | 规划链路 |

## 与整栈的关系

调试顺序建议：先单域跑通配置与插件，再整栈验证链路。反过来会同时面对配置、装配与数据
三类问题。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["单域启动：配置 + 插件"] --> B["两域：数据依赖"]
  B --> C["整栈：闭环"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class C process
  class B data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 提示找不到配置文件 | 路径错或工作目录不对 | 用绝对路径，或回到仓库根 |
| 配置解析失败 | 文件内容与 proto 不匹配 | 按报错行号修字段名 |
| 插件加载失败 | 插件名拼错或库未加载 | 核对注册名，检查库路径 |
| 启动后立即退出 | 服务器初始化返回失败 | 看最后一条错误日志 |
| 参数改了没反应 | 命中了另一份配置 | 按查找顺序核对 |

## 小结

单域启动是框架层最快的验证手段：一个进程、一份配置、一条日志。判断标准只有一条——
日志里打印的配置路径与你指定的完全一致。

## 延伸阅读

- 启动步骤：[框架架构](03_architecture.md)
- 配置查找顺序：[配置管线](04_configuration.md)
- 插件名从哪来：[插件系统](06_plugin_system.md)
