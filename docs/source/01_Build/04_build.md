# 编译与模块化

编译只有两个决定：选哪个预设、开哪些域。autocmake 负责把这两件事变成可重放的配置。

本仓库是一棵超工程：根 `CMakeLists.txt` 不拥有业务逻辑，只负责「把兄弟包嵌进来、把域挂上去、
安装出去」。理解两层开关与 `autonomy_modules()` 的机制，是裁剪体积与排错的前提。

## 编译与开关

### 问题与适用场景

同一个仓库要产出三种东西：验工具链的最小构建、交付用的完整 Release、板端交叉编译。三者的差别
几乎全在 CMake 缓存变量里，因此仓库用 `CMakePresets.json` 把它们固定成 3 个预设——预设不是便捷
脚本，而是团队对「一套完整构建」的定义。

| 场景 | 用哪个预设 | 理由 |
|---|---|---|
| 第一次配环境、验工具链 | `autonomy-minimal` | 只编 common/transform/vehicle，出问题好定位 |
| 交付镜像 | `release` | 域全开，关可视化与文档 |
| 板端 | 板端交叉预设 | 换交叉工具链，关测试与 GUI |
| 只编某个包 | `scripts/build_autonomy_autocmake.sh select` | autocmake 包级选择 |

### 三个预设

![3 个预设的开关矩阵](images/fig_build_presets.svg)

| 预设 | 构建目录 | 类型 | 关键差异 |
|---|---|---|---|
| `autonomy-minimal` | `build/autonomy-minimal` | Debug | 只开 `COMMON`/`TRANSFORM`/`VEHICLE`，其余 11 个域 OFF |
| `release` | `build/release` | Release | 域开关继承默认（全开），`BUILD_AUTOVIZ=OFF` |
| 板端交叉 | `build/board` | Release | `CMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake`，关测试与 GUI |

三者都用 Ninja。`autonomy-minimal` 还额外置 `BUILD_TEST=ON`、`FORCE_DEBUG_BUILD=ON`，并把
`AUTOLINK_BUILD_PYTHON`、`AUTOMSGS_BUILD_*` 全部关掉——它的用途是「用最小代价验证编译器与
依赖」，不是跑功能。

```bash
cmake --preset release
cmake --build --preset release -j"$(nproc)"
```

预设里没有 `CMAKE_INSTALL_PREFIX`，安装路径由 `cmake --install build/release --prefix <dir>` 决定。

### 两层开关

| 层 | 前缀 | 例子 | 谁声明 |
|---|---|---|---|
| 业务域 | `AUTONOMY_BUILD_<MOD>` | `AUTONOMY_BUILD_PLANNING` | `autonomy_modules()` 按目录 GLOB 生成 |
| 产品与能力 | `BUILD_*` | `BUILD_GRPC`、`BUILD_AUTOVIZ` | 根 `CMakeLists.txt` 里 `option()` 显式声明 |

两层正交：关可视化不影响规划，关规划则依赖它的任务域无法配置。混用是最常见的裁剪错误——写
`-DBUILD_PLANNING=OFF` 不会关掉规划域，因为规划域读的是 `AUTONOMY_BUILD_PLANNING`；那个
`BUILD_PLANNING` 根本不存在——CMake 会在配置末尾列一条
`Manually-specified variables were not used by the project: BUILD_PLANNING`，但构建照常进行，
于是很容易被当成「已生效」。

$$
\text{域是否编译}:\ \texttt{AUTONOMY\_BUILD\_}<MOD>\qquad
\text{周边是否编译}:\ \texttt{BUILD\_}<FEATURE>
$$

### 配置阶段做了什么

根 `CMakeLists.txt` 的顺序是固定的，改一处就会连带影响后面：

| 步 | 调用 | 作用 |
|---|---|---|
| 1 | `find_package(autocmake CONFIG QUIET)` | 找不到就用仓库内 `./autocmake` |
| 2 | `autonomy_modules()` | GLOB `autonomy/*/CMakeLists.txt`，生成 `AUTONOMY_BUILD_<MOD>` |
| 3 | `autonomy_embed_siblings()` | `add_subdirectory(automsgs/autolink)` 并写 stub `*Config.cmake` |
| 4 | `autocmake_build(QUIT)` | 逐个 `find_package(<build_depend>)`，任一 REQUIRED 缺失即中止 |
| 5 | `autonomy_add_proto()` | 域内 `.proto` 汇总成 `autonomy_proto` |
| 6 | `autonomy_add_domains()` | 逐域 `add_subdirectory`，产出 `autonomy::autonomy` |
| 7 | `autonomy_add_companions()` | 兄弟包（autoviz/automanip 等）在域之后编 |
| 8 | `autonomy_install_headers()` + `autocmake_package()` | 装头文件、写 Config |

第 3 步有个细节值得记：`autonomy_embed_siblings()` 会**写 stub `*Config.cmake`**，让后面的
`find_package` 与 `package.xml` 解析把 `automsgs`/`autolink` 认为「已安装」。这就是为什么单仓
构建不需要先装兄弟包。

第 4 步是 `QUIT`：第一个缺依赖就停，而不是继续配置到 80% 再报一堆错。这也是「配环境失败时
日志只有一行」的正常原因。

### 只编一部分

`AUTONOMY_BUILD_MODULES` 提供第三个入口：给出项目或域列表，配置阶段直接裁剪。

```bash
# 只编两个域
cmake -S . -B build/partial -GNinja -DAUTONOMY_BUILD_MODULES="autonomy/map;autonomy/planning"
# 或走脚本（autocmake 包级选择）
scripts/build_autonomy_autocmake.sh select automsgs autolink autonomy
```

裁剪时会走 `cmake/SelectModules.cmake` 的 `autonomy_resolve_modules()`，同时打印
`Selected projects: …; autonomy domains: …`。如果这个列表为空，`autonomy_add_companions()` 会直接
返回——此时没有域可编，构建成功但产物为空。

### 域依赖规则

域之间是单向依赖，配置阶段就会暴露缺失：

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

只开 `planning` 而不开 `map` 时，配置阶段就会因为找不到地图目标而失败，而不是编到链接期才炸。

### 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[CMakePresets.json] --> B[cmake --preset]
  B --> C[autonomy_modules]
  C --> D[AUTONOMY_BUILD_<MOD>]
  D --> E[AUTONOMY_ENABLED_MODULES]
  E --> F[autonomy_add_proto]
  F --> G[autonomy::autonomy]
  G --> H[companions]
  H --> I[install / Config]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,D,E,G,H,I process
  class F data
  class A,B external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `CMAKE_BUILD_TYPE` | CMake STRING，`Release`（未设时强制） | 优化级别 | 设成 Debug 全量构建慢数倍 |
| `BUILD_GRPC` | CMake BOOL，ON | bridge 与 gRPC 代码生成 | 关了则 `autonomy.bridge` 不存在 |
| `BUILD_AUTOVIZ` | CMake BOOL，ON | 可视化 | 关了不生成 autoviz，对板端是必需的 |
| `BUILD_TOOLS` | CMake BOOL，ON | 工具目标 | 关了 `autonomy.tools` 不可用 |
| `BUILD_TEST` | CMake BOOL，OFF | 单元测试 | 打开会显著拉长构建 |
| `BUILD_DOCS` | CMake BOOL，OFF | Sphinx 文档 | 打开需要 Sphinx 依赖 |
| `BUILD_PROMETHEUS` | CMake BOOL，OFF | 指标导出 | 打开需要 prometheus-cpp |
| `AUTONOMY_BUILD_MODULES` | CMake STRING，空 | 显式模块列表 | 列表为空时产物为空但仍「构建成功」 |

`CMAKE_BUILD_TYPE` 有一处特别处理：

```cmake
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
```

没有这个默认值时，Ninja 单配置生成器会按「空类型」编，优化级别为 0——表现是编译很慢、运行也
慢，但没有任何报错。

### 使用指南

第一次构建建议按预设走一遍，确认工具链无误：

```bash
cmake --preset autonomy-minimal && cmake --build --preset autonomy-minimal -j"$(nproc)"
```

再切到 release 全量：

```bash
cmake --preset release && cmake --build --preset release -j"$(nproc)"
```

要确认某个域到底编了没有，看配置摘要而不是看目录：

```bash
cmake -S . -B build/check -GNinja -DAUTONOMY_BUILD_MODULES="autonomy/map" 2>&1 | grep -i 'Selected projects'
```

### 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 配置一行报错就停 | `autocmake_build(QUIT)` 的首个缺依赖 | 装该依赖后重跑 |
| `-DBUILD_PLANNING=OFF` 无效 | 域开关前缀是 `AUTONOMY_BUILD_` | 改用 `AUTONOMY_BUILD_PLANNING` |
| 构建成功但没有产物 | `AUTONOMY_BUILD_MODULES` 解析出空域列表 | 检查打印的 domains 列表 |
| 编译很慢、运行也慢 | `CMAKE_BUILD_TYPE` 为空 | 显式给 Release |
| 找不到 automsgs/autolink | 未走根 CMakeLists | 从仓库根配置，不要单独配子目录 |
| 板端链接失败 | 未指定 toolchain 文件 | 给 `CMAKE_TOOLCHAIN_FILE` 指向交叉工具链 |

`autocmake` 是一套可安装的 CMake 模块加一个工作空间命令。包自己只写一份 `CMakeLists.txt`，
依赖解析、目标定义、安装导出都由宏完成；多包的构建顺序由 `autocmake` 命令排。

## autocmake

### autocmake 安装

```bash
cmake -S autocmake -B autocmake/build
cmake --build autocmake/build
cmake --install autocmake/build --prefix "$HOME/autocmake"
```

下游配置时加 `-DCMAKE_PREFIX_PATH=$HOME/autocmake`；还没安装时用
`-Dautocmake_DIR=<autocmake 的 build 目录>` 直接指过去。要求 CMake 3.20，C++ 默认 17。

装好之后前缀里有 `bin/autocmake`、`lib/cmake/autocmake/` 下的配置与模块目录，以及 `codecheck/`
与 `tools/`。版本按主版本兼容：`find_package(autocmake 0.1 CONFIG REQUIRED)` 接受 0.1.x，不接受 1.x。

### autocmake 的装配顺序

| 顺序 | 调用 | 作用 |
|---|---|---|
| 1 | `project()` | 包名，版本可省略 |
| 2 | `find_package(autocmake CONFIG REQUIRED)` | 载入宏 |
| 3 | `autocmake_project()` | 定布局、C++ 标准，读清单 |
| 4 | `autocmake_find()` | 可选，必须在 `autocmake_build` 之前 |
| 5 | `autocmake_build()` | 按清单找依赖，打开测试 |
| 6 | `autocmake_library()` 等 | 定义库、可执行、测试、protobuf 目标 |
| 7 | `autocmake_export()` | 可选，必须在收尾之前 |
| 8 | `autocmake_package()` 或 `autocmake_install()` | 收尾，只能出现一次 |

顺序是硬约束：宏之间传递变量，跳步会让后面的宏读到空值，报错信息通常指向错误的文件。

### autocmake 依赖声明

依赖写在 `package.xml` 里，与包管理器同一份清单。标签分两类：构建期与运行期。版本约束写在标签属性上，
不满足时在 configure 阶段就失败，不会拖到链接。

条件依赖用属性表达，例如只在某平台启用。解析结果可以在 configure 日志里看到，怀疑依赖没生效就先看它。

### autocmake 宏分组

| 组 | 典型宏 | 用途 |
|---|---|---|
| 配置 | `autocmake_project`、`autocmake_find` | 布局、标准、依赖搜索 |
| 目标 | `autocmake_library`、`autocmake_binary`、`autocmake_protobuf` | 定义产物 |
| 测试 | `autocmake_test` | 注册到 CTest |
| 收尾 | `autocmake_export`、`autocmake_package`、`autocmake_install` | 导出与安装 |

常用的 `-D` 开关有三个：测试开关、安装前缀、静态或动态库的选择。其余开关由 `autocmake` 自己定义，
`cmake -LH` 能看到全部。

### autocmake 工作空间

`autocmake` 命令负责发现与排序：在仓库根运行，它读出各包的清单，按依赖关系排出一张构建顺序表，
再依次配置与编译。单个包出问题不会让整表失效，命令会报出是哪个包、缺哪个依赖。

常用子命令是列出、排序、构建三种。加包不需要改脚本，只要新包的 `package.xml` 写对，
下次运行就会出现在顺序表里。

### 什么时候不用 autocmake

上游已有成熟构建系统、或者只需要编一个独立小工具时，直接写 `CMakeLists.txt` 更省事。
`autocmake` 的价值在多包与统一导出，单包场景收益有限。
