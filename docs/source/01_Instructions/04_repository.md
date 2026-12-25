# 仓库与生态

东西在哪、开关叫什么、产物长什么样、怎么加东西——这四个问题构成本章。前面几章讲系统，这一章讲
这棵树本身。

## 问题与适用场景

新人接手时最常见的三个问题都能在本页找到答案：某个功能在哪个目录、改了它要重编什么、构建产物叫什么
名字。名字这一项尤其容易错——库名、别名、可执行名是三套不同的写法。

| 你想知道 | 看哪一节 |
|---|---|
| 某功能在哪 | 顶层目录、业务域清单 |
| 改完要重编什么 | 构建目标与依赖 |
| 目标叫什么 | 命名约定 |
| 加一个域怎么加 | 扩展路径 |

## 顶层目录

![仓库顶层八个目录，以及由根 CMakeLists 纳入构建的五个](images/fig_repo_map.png)

八个平级目录里，五个由根 `CMakeLists.txt` 纳入构建：`automsgs` / `autolink` 由
`autonomy_embed_siblings()` 恒定嵌入，`autodriver` / `automanip` 默认随 `autonomy_add_companions()`
加入，`autoviz` 受 `BUILD_AUTOVIZ` 控制。`autosim`、`autoloop` 各自独立运行，`ansible` 是剧本目录。

| 包 | 内容 | 何时参与构建 |
|---|---|---|
| `automsgs` | protobuf 消息与 RPC | 恒定嵌入 |
| `autolink` | IPC 运行时与 CLI | 恒定嵌入 |
| `autodriver` | 底盘与传感器 HAL | 恒定嵌入 |
| `automanip` | 机械臂 / 足式参考实现 | 默认嵌入 |
| `autoviz` | Qt6 + Ogre 可视化 | `BUILD_AUTOVIZ` 控制 |
| `autosim` | 多后端仿真：Habitat / Isaac / MuJoCo / Gazebo Sim / fake（Python，不在 CMake 域图内） | 独立运行 |
| `autoloop` | 数据闭环与录制 | 随启动文件使用 |
| `ansible` | 部署编排与交叉发布 | 独立工具链 |

支撑目录：`autonomy/`（15 个域目录）、`cmake/`（模块、嵌入、导出）、`docker/`（x86 与 ARM 镜像）、
`scripts/`（安装、校验、训练）、`docs/`（本手册）、`benchmark/`（性能基准）。

读代码的顺序建议 `autonomy/common` → `automsgs/proto` → `autolink` → 你负责的域。前三个定义了公共工具、
数据结构与传输方式，跳过它们直接读算法会遇到大量不认识的类型。

## 十五个域目录

`autonomy/` 下每个目录是一个域，可独立编译，开关为 `AUTONOMY_BUILD_<DOMAIN>`：

| 域 | 库目标 / 别名 | 可执行文件 |
|---|---|---|
| `common` | `autonomy_common` / `autonomy::common` | — |
| `transform` | `autonomy_transform` / `autonomy::transform` | — |
| `vehicle` | `autonomy_vehicle` / `autonomy::vehicle` | — |
| `map` | `autonomy_map` / `autonomy::map` | —（被加载，无独立进程） |
| `localization` | `autonomy_localization` / `autonomy::localization` | `autonomy.localization`、`autonomy.ekf` |
| `perception` | `autonomy_perception` / `autonomy::perception` | 回放与桩工具；主链路以 `perception.dag` 组件加载，见下文说明 |
| `planning` | `autonomy_planning` / `autonomy::planning` | `autonomy.planning` |
| `control` | `autonomy_control` / `autonomy::control` | `autonomy.control` |
| `prediction` | `autonomy_prediction` / `autonomy::prediction` | —（仅接口） |
| `task` | `autonomy_task` / `autonomy::task` | `autonomy.task` |
| `system` | `autonomy_system` / `autonomy::system` | `autonomy.monitor`、`autonomy.ota` |
| `bridge` | `autonomy_bridge` / `autonomy::bridge` | `autonomy.bridge` |
| `audio` | `autonomy_audio` / `autonomy::audio` | 以 DAG 方式启动（`audio.dag`） |
| `sensor` | `autonomy_sensor` / `autonomy::sensor` | — |
| `tools` | 辅助目标 | 仓库级工具 |

有一处现状需要点明：`autonomy.launch` 里 perception 写的是 `autonomy.perception --conf=autonomy.pb.txt`，
但 CMake 目标列表里没有这个二进制（只有回放、桩与房间分割工具）。perception 的主链路以
`perception.dag` 交给 mainboard 加载，与 `audio` 的启动方式一致。以启动文件为准跑不通时，
先核对这一项。

三套命名要分清：CMake 目标 `autonomy_<domain>`、CMake 别名 `autonomy::<domain>`、可执行文件
`autonomy.<domain>`（点号）。别名在部分域的头注释里仍写作 `autonomy::autonomy_<domain>`，那是旧注释；
以各域 `CMakeLists.txt` 里的 `add_library(autonomy::<domain> ALIAS …)` 为准。

## 构建目标与依赖

域之间是单向依赖，`CMakeLists.txt` 的 `DEPENDENCIES` 是唯一声明处，代码里不允许「顺手 include」：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  transform["transform"] --> map["map"]
  transform --> localization["localization"]
  map --> planning["planning"]
  map --> control["control"]
  planning --> task["task"]
  control --> task["task"]
  control --> sensor["sensor"]

  subgraph base["只链接基础层"]
    vehicle["vehicle"]
    perception["perception"]
    prediction["prediction"]
  end

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class transform,localization,planning,control,task,sensor,base,vehicle,perception,prediction process
  class map data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

图去掉传递边：`task` 实际同时链接 `transform`、`map`、`planning`、`control`，画出来的只有直接上游。
每个域还直接链接 `common` 与 `automsgs` 生成代码（`autonomy_proto`），这两条边省略。

改一个域要重编多少，取决于谁链接了它：改 `common` 或生成代码几乎全网重编；改 `control` 触达
`task`、`sensor` 与最终二进制；改 `localization` 只影响直接链接它的可执行文件。判断方法是看该库
在谁 `DEPENDENCIES` 里。

## 编译开关

| 开关 | 作用 | 默认 |
|---|---|---|
| `BUILD_GRPC` | gRPC 与桥接进程 | ON |
| `BUILD_AUTOVIZ` | 可视化 | ON |
| `BUILD_TOOLS` | 工具目标 | ON |
| `BUILD_TEST` | 单元测试 | OFF |
| `BUILD_DOCS` | Sphinx 文档 | OFF |
| `BUILD_PROMETHEUS` | 指标上报 | OFF |
| `AUTONOMY_BUILD_<DOMAIN>` | 单个域 | 由 `autonomy_modules()` 按目录生成 |

前六个是根 `CMakeLists.txt` 里的 `option()`；最后一个由 `autonomy_modules()` 遍历 `autonomy/*/CMakeLists.txt`
自动生成——写错前缀（例如 `BUILD_PLANNING`）不会报错，只会被 CMake 列进「未使用的变量」。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[package.xml] --> B[autocmake_build]
  B --> C[embed siblings]
  C --> D[autonomy_add_proto]
  D --> E[autonomy_add_domains]
  E --> F[companions]
  F --> G[install]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,E,F,G process
  class D data
  class B external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 构建配置

`build_depend` 这类字段属于 `package.xml`，`AUTONOMY_BUILD_MODULES` 属于 CMake 缓存，两者不是同一层：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `build_depend` | `package.xml` 字段，只有四项：Eigen3、glog、Threads、Ceres | 声明硬依赖 | 漏写时上游包在干净环境里编不过 |
| `AUTONOMY_BUILD_MODULES` | CMake STRING，空 | 只编指定模块（分号分隔） | 写错域名时该域被跳过，构建「成功」但没有产物 |

其余依赖由各域 `autocmake_find` 探测，不写进 `package.xml`；各包根目录的 `README.md` 只写该包自身的
职责与最小用法，不是配置来源。

## 使用指南

定位一个功能属于哪个域，从目录名入手最快：`ls autonomy/`。确认某域是否参与构建，看配置摘要：

```bash
cmake -S . -B build/check -GNinja 2>&1 | grep -i 'autonomy domains'
```

确认某个可执行文件来自哪个域：

```bash
grep -rn 'autocmake_binary(autonomy\.' autonomy/*/CMakeLists.txt
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `-DBUILD_PLANNING=OFF` 无效 | 域开关前缀是 `AUTONOMY_BUILD_` | 改用 `AUTONOMY_BUILD_PLANNING` |
| 找不到 `autonomy::planning` | 该域未编或用错别名 | 查 `ALIAS` 行与开关 |
| 改 `common` 后编译很久 | 依赖面最大 | 属预期；用 ccache 或只编目标 |
| 新加目录没进构建 | 未在 `autonomy/` 下且有 `CMakeLists.txt` | `autonomy_modules()` 按 GLOB 收集 |
| `autosim` 不在 CMake 目标里 | 它是 Python 包 | 用 `autosim/scripts/run.py` 启动 |

## 小结

五个兄弟包由根 CMakeLists 嵌入，十四个域由 `autonomy_modules()` 生成开关。三套命名（`autonomy_x`、
`autonomy::x`、`autonomy.x`）不要混用。`map` 是库不是进程，`prediction` 只有接口，`autosim` 是 Python
包不进 CMake 域图——这三点是与目录直觉最容易冲突的地方。

## 延伸阅读

- 八步装配顺序：[框架架构](../05_Framework/03_architecture.md)
- 开关与预设：[编译与模块化](../02_Installation/06_build.md)
- 消息仓库结构：[消息模型](../14_Commsgs/03_schema.md)
- 部署编排：[交叉编译发布](../02_Installation/09_embedded_board.md)
