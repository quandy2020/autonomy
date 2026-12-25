# 插件系统

插件让算法可以在不改服务器的前提下替换。本仓库的插件机制由 `autolink/autolink/plugin_manager/`
提供：三条注册路径、一次按类名的解析、以及一个必须遵守的约束——插件与主程序必须用同一套
编译器与标准库构建。本页说明这四件事。

## 问题与适用场景

同一个规划器接口下要放 NavFn、Theta*、FAR 等五六个实现，且不同机器人只启用其中一两个。若
用 `if/else` 分发，新增算法要改服务器；若用纯链接期多态，未用到的实现也会进二进制。插件把
「有哪些实现」与「用哪个实现」分开：前者在构建期固定，后者在配置里决定。

| 场景 | 结论 | 理由 |
|---|---|---|
| 换规划器或控制器 | 改配置即可 | 插件 id 在 `*.pb.txt` 里 |
| 新增一个算法 | 实现 + 注册 + 登记库 | 三步，见下文 |
| 需要第三方二进制插件 | 用 XML 描述文件 | 不必重新编译主程序 |
| 需要确定性体积的产线镜像 | 用进程内链接 | 没有运行时加载，启动失败更早 |

## 三条注册路径

![三条注册路径与各自的类名来源，决定插件能否被找到](images/fig_plugin_paths.png)

| 路径 | 机制 | 类名来源 |
|---|---|---|
| 进程内链接 | `CLASS_LOADER_REGISTER_CLASS(Derived, Base)` 静态注册 | 编译期写死 |
| 外部 `.so` + XML | `PluginManager::LoadPlugin(xml)` 读描述文件 | XML 里的 `type` 属性 |
| 索引文件 | `FindPluginIndexAndLoad(dir)` 按索引批量加载 | 索引里登记的库 |

第一条是仓库里的默认做法。控制器这样注册（`graceful_controller/controller.cpp` 末尾）：

```cpp
CLASS_LOADER_REGISTER_CLASS(autonomy::control::controller::GracefulController,
                            autonomy::control::controller::Controller);
```

宏只带两个参数：派生类与基类，**没有名字参数**。类名即插件名，所以改名等于破坏配置兼容性。

第二条用于外部插件。描述文件是一个极小的 XML（`planning/conf/plugins/example_planner_plugin.xml`）：

```xml
<library path="lib/libmy_planner_plugin.so">
  <class type="MyCustomPlanner"
         base_class="autonomy::planning::common::GlobalPlanner"/>
</library>
```

`path` 相对安装目录，`type` 是类名，`base_class` 决定它能被哪类服务器使用。这个 XML 由
`ProcessPluginDescriptionFile()` 解析，之后 `CreateInstance()` 就能按 `type` 找到它。

第三条是索引：`FindPluginIndexAndLoad()` 接收索引所在**目录**，按清单里的条目批量加载，适合一次装载一整套算法。另有 `LoadInstalledPlugins()` 直接扫描安装目录，是产线镜像里最省事的一种——不需要知道具体文件名。

## 解析顺序

`CreateInstance(name)` 的判定是三级瀑布：

$$
\text{instance}(n)=\begin{cases}
\text{工厂创建}(n) & \text{已加载}\ n\\
\text{工厂创建}(n) & \text{CheckAndLoadPluginLibrary}(n)\ \text{成功}\\
\varnothing\ (\text{nullptr}) & \text{两者都失败}
\end{cases}
$$

第二级会去查「这个类属于哪个库」，必要时把 `.so` 载入并执行其中的静态注册代码。返回 `nullptr`
时服务器不会崩，但依赖该实例的模块会初始化失败——这就是「插件没加载」时看到的典型现象：
节点起来了，但那个功能永远返回失败。

## 名字与选择

服务器配置里的写法是 `id:ClassName` 或只写 `id`：

```text
controller_plugins: "graceful_controller:GracefulController"
controller_plugins: "mppi_controller:MppiController"
```

| 部分 | 作用 | 谁读 |
|---|---|---|
| `id` | 配置与请求里引用它的名字 | `default_controller_id`、行为树端口 |
| `ClassName` | 传给 `CreateInstance` 的类名 | 插件管理器 |

两者分开的好处是同一份实现可以有多个实例名（不同参数）。`planner_plugins`、
`controller_plugins`、地图层的 `plugins` 都遵循这套写法；`smoother_plugins` 不参与加载。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[*.pb.txt 里的 id:ClassName] --> B[服务器初始化]
  B --> C[PluginManager::CreateInstance]
  C --> D{已加载？}
  D -->|否| E[CheckAndLoadPluginLibrary]
  D -->|是| F[工厂创建]
  E --> F
  F --> G[实例从 proto 选项读参数]
  G --> H[注册进服务器插件表]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,E,F,H process
  class A,G data
  class D decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 阶段 | 负责方 | 失败后果 |
|---|---|---|
| 注册 | 插件编译单元（静态初始化） | 类名查不到 |
| 加载 | `PluginManager` | `.so` 路径错、ABI 不匹配 |
| 创建 | 工厂 | 构造抛异常，实例为空 |
| 配置 | 实例自己 | `Initialize()` 失败，模块拒绝启动 |

最后一列是分层的关键：前三步在服务器启动时一次性完成，第四步在 `Initialize()` 里做，失败会
带着具体错误信息退出，而不是等到第一次调用时才崩。

## 参数

插件本身没有统一参数，但影响它能否被加载的几项在服务器配置里：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `controller_plugins` | repeated string，`controller.pb.txt` 已登记 5 个 | 可用控制器列表，每项形如 `id:Class` | 漏登记时 `CreateInstance` 返回空 |
| `planner_plugins` | repeated string，见 `planner.pb.txt` | 可用规划器列表 | 同上 |
| `smoother_plugins` | repeated string（不生效） | 列表不被读取；平滑器固定为 SimpleSmoother | 填了也不会换实现 |
| `controller_plugin_libraries` | repeated string，空 | 外部 `.so` 描述文件 | 路径错时外部插件全部加载失败 |
| `default_controller_id` | string，`navigator.pb.txt` 等 | 默认用哪个 id | 指向未登记的 id 时每次请求都失败 |

`controller_plugin_libraries` 与 `controller_plugins` 是两个层次：前者告诉管理器「去哪加载」，
后者告诉服务器「有哪几个可用」。只写前者不写后者，插件被加载但不会实例化。

## 使用指南

新增一个进程内插件分三步：

```text
1. 继承基类，实现接口（例如 Controller）
2. 文件末尾 CLASS_LOADER_REGISTER_CLASS(MyController, Controller)
3. 在 *.pb.txt 的 controller_plugins 里加 "my_controller:MyController"
```

外部插件多一步：把 `.so` 与 XML 装到 `share/autonomy/<域>_plugins/`，再在
`controller_plugin_libraries` 里给出 XML 路径。

验证是否真的加载成功，看初始化日志里的插件表，而不是看配置文件：

```text
INFO controller_server: plugins=[graceful_controller, mppi_controller, ...]
```

请求里指定的 id 不在这个表里，会得到明确的「无效插件」错误码，而不是静默回退到默认值。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即报 `plugin of class X not found` | 未注册或未登记 | 检查宏与 `*_plugins` 列表 |
| 外部插件加载失败 | `.so` 路径或 `base_class` 不符 | 核对 XML 与安装目录 |
| 加载成功但请求报无效插件 | 只写了 libraries 未写 plugins | 两个都补 |
| 换了编译器后崩在加载 | ABI 不兼容 | 与主程序同批、同工具链构建 |
| 同一算法要两套参数 | 只登记了一个 id | 用两个 id 指向同一 ClassName |
| 改名后旧配置失效 | 类名即插件名 | 保留旧名的转发类，或改配置 |

最后一条是这套机制的固有代价：类名没有独立的注册名，改名就是破坏性变更。需要重命名时，
保留一个继承自新类、仅用于兼容旧配置的空壳类。

## 小结

三条注册路径的区别只在「类名从哪来」，解析都走 `CreateInstance` 的三级瀑布。配置里的
`id:ClassName` 把「引用名」与「实现名」分开，同一实现可以有多个实例名。类名即插件名，改名
属于破坏性变更；插件与主程序必须同工具链构建。

## 延伸阅读

- 模块服务器如何组装：[模块服务器](05_module_servers.md)
- 配置分层与加载顺序：[配置系统](04_configuration.md)
- 规划器的五个实现：[规划算法总览](../08_Planning/02_planner_algorithms.md)
- 控制器的七个实现：[控制器总览](../09_Control/04_controller_algorithms.md)

接下来读：[消息集成](07_commsgs_integration.md)。
