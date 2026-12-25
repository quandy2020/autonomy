# 框架综述

六个维度没有一栏全胜：配置类型安全与启动确定性站在本栈一侧；配置可读性、生态工具与热更新
站在 ROS 2 一侧。

## 问题与适用场景

选框架时真正要回答的是三个问题：配置改错能不能在启动时暴露、换算法要不要重编服务器、出问题时
能不能只重启一个域。这三条决定了量产部署的维护成本，比「功能多少」更影响长期开销。

![六个维度的取舍对照，每列一个维度](images/fig_framework_tradeoffs.png)

## 六个维度的对照

| 决策 | 本栈 | ROS 2 风格 | 主要影响 |
|---|---|---|---|
| 配置格式 | protobuf 文本 | YAML + 参数服务 | 字段名拼错是报错还是静默忽略 |
| 配置查找 | 五道闸，先命中生效 | 启动文件参数与覆盖 | 「改了为什么不生效」的定位难度 |
| 算法扩展 | `autolink` class_loader，**类名即插件名** | 插件库 + 资源索引 | 改名是否破坏兼容 |
| 进程划分 | 每域一个可执行文件 | 组件容器或每节点一进程 | 能否按域重启 |
| 生命周期 | 构造即就绪 | 状态机（配置/激活分离） | 能否热切换 |
| 时间基 | 100 ns tick 的 UTS 时钟 | `rclcpp::Time`（纳秒 + RCL 时钟） | 跨层换算点 |

前两条影响最大：配置格式决定「错误能否被拦住」，查找顺序决定「改完为何没效果」。

## protobuf 配置的取舍

| 得到 | 付出 |
|---|---|
| 字段名与类型在解析期校验 | 改 `.proto` 要重新生成代码 |
| 同一套工具解析与打印（`--print-config`） | 手写编辑不如 YAML 直观 |
| 可用 `optional` 区分「零」与「未设置」 | 需要显式声明，容易漏 |

第三条是这套配置最有价值的地方。`SchedulerOptions.allow_preemption` 用 `optional` 表达「未设置即
启用」，`NavigateOptions` 的五个字段同理。YAML 里做不到这一点：`allow_preemption: false` 与
「没写这一项」在解析后是同一个值。

$$
\text{proto3 标量}:\ \text{unset}\equiv0\qquad
\text{optional 标量}:\ \text{unset}\ne0
$$

## 插件模型的取舍

一个必须说清的细节：插件的注册名**就是 C++ 类名**。

```cpp
CLASS_LOADER_REGISTER_CLASS(autonomy::control::controller::GracefulController, Controller);
```

宏只有两个参数（派生类、基类），没有独立的名字参数。配置里写 `id:ClassName` 时，`id` 是给服务器
与请求引用的别名，`ClassName` 才是插件管理器查找的键。

| 得到 | 付出 |
|---|---|
| 注册不需要额外命名，不会出现「名字与类不一致」 | 重命名类等于破坏配置兼容 |
| 同一实现可用多个 id（不同参数） | 需要为每个 id 各写一行配置 |
| 查找路径短，`CreateInstance` 三级瀑布 | 外部插件要额外写描述 XML |

这条模型与 ROS 2 的 `pluginlib` 不同：后者用资源索引把「包名 + 类名」映射到库文件，改名只要同步
索引；本栈类名即键，改名必须保留一个兼容用的空壳类。

## 生命周期模型的取舍

| 得到 | 付出 |
|---|---|
| 启动路径短，构造完成即可服务 | 无法表达「已配置但未激活」 |
| 失败即退出，行为可复现 | 不支持热切换配置 |
| 插件注册表构造后不可变，无并发换实现问题 | 换插件必须重启进程 |

「构造即就绪」的代价在需要不停机升级时最明显。本栈用「重启进程」替代热更新，理由是重启更容易
验证：进程起来就说明配置解析、插件加载、通道创建三步都过了。对在线服务，状态机模型更合适。

## 进程隔离的取舍

| 得到 | 付出 |
|---|---|
| 单域崩溃不影响其它域 | 跨域只能经通道，无法共享内存对象 |
| 可按域单独重启、单独限资源 | 启动顺序需要人工或编排保证 |
| 每域日志独立，易定位 | 进程数多，内存与句柄开销上升 |

第二条在实际部署中最容易出问题：定位没起来时规划能启动但算不出路径（TF 缺失），表现为「进程
健康、功能不可用」。这也是 `AutolinkTfListener` 失败只告警的直接原因。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A[配置 pb.txt] --> B[域进程]
  B -->|action/service| C[任务层]
  B -->|通道| D[其它域进程]
  B -->|gRPC| E[平台侧]
  A2[同一条配置] -.->|重启| B

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A2 entry
  class B,C,D process
  class A data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

三条对外路径各有消费者：action/service 给行为树，通道给兄弟域，gRPC 给平台。框架本身不区分它们，
区分发生在各 Server 的构造里。

## 结论

| 结论 | 何时不成立 |
|---|---|
| 配置错误在启动暴露 | 用 `optional` 且默认值不安全时（如默认启用实验特性） |
| 换算法只改配置 | 改了插件接口或类名时 |
| 按域重启即可升级 | 需要保持连接不断（如遥控中）时 |

## 使用指南

判断本项目是否适合当前任务，按顺序问三个问题：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  Q1{"单机为主、硬件受限？"} -->|否| R1["ROS 2 生态更省事"]
  Q1 -->|是| Q2{"研究阶段频繁热改参数？"}
  Q2 -->|是| R2["参数服务更合适"]
  Q2 -->|否| Q3{"需要与外部 ROS 生态互通？"}
  Q3 -->|是| R3["走 bridge / autolink 的 ROS 适配"]
  Q3 -->|否| R4["本栈更合适"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class R2 entry
  class R4 process
  class Q1,Q2,Q3 decision
  class R1,R3 external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

三个问题都落在「本栈更合适」一侧时，收益主要来自：启动可预测、配置类型安全、单域可重启。

反过来，需要大规模多机协作、依赖大量现成 ROS 包时，本栈的隔离模型反而是负担——每个域都要
自己写桥接。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 改配置无效 | 更靠前的文件命中 | 看 `load conf:` 日志 |
| 插件改名后配置失效 | 类名即插件名 | 保留兼容空壳类 |
| 想热切换插件 | 注册表构造后不可变 | 改配置后重启 |
| 进程健康但功能不可用 | 前置域未起（TF、地图） | 查上游与告警日志 |
| 跨域共享大对象 | 只支持通道 | 用共享内存通道传递，或合并进程 |

## 小结

六个维度里没有一栏全胜：配置类型安全与启动确定性站在本栈一侧，配置可读性、生态工具、热更新
站在 ROS 2 一侧。插件名与类名合一、进程按域隔离、构造即就绪是三条最深的设计选择，各自都有
明确的适用边界。

## 延伸阅读

- 五道配置查找：[配置管线](04_configuration.md)
- 插件注册与解析：[插件系统](06_plugin_system.md)
- 六阶段启动与失败痕迹：[框架架构](03_architecture.md)
- 通信层的实现：[通信架构](../03_Communication/01_architecture.md)

章末向下：[定位指南](../06_Localization/00_guide.md)。
