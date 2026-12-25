# 构建问题

构建阶段的问题落在三层：配置、编译、链接。先判断层，再查；判断依据是日志里第一条错误出现在
`CMake Error`（配置）、编译器报告（编译）还是 `ld`（链接）。

![三个预设与它们真正的差别](images/fig_build_presets_faq.png)

`CMakePresets.json` 里只有 `autonomy-minimal`、`jdr-board`、`release` 三个预设。三者都设了
`BUILD_AUTOVIZ=OFF`；域开关默认全 ON——这是「我只想编一个域，怎么全在编」的根源。

## 配置阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| 找不到包 | 前缀里没有 | 跑依赖脚本，或用 `--prefix` 指定 |
| 开关组合不成立 | 开了下游没开上游 | 先开依赖域，或整体用预设 |
| 改了开关不生效 | CMake 缓存里还是旧值 | 删构建目录重配 |
| 报 `Unknown build module` | `AUTONOMY_BUILD_MODULES` 里的路径不存在 | 照报错里 supported 列表改 |

第三条最常见。CMake 把上次的值写进 `CMakeCache.txt`，改 `CMakePresets.json` 或命令行默认值
都不会覆盖已缓存项。判断方法是在构建目录里查缓存文件的实际值，而不是看预设文件写的是什么。

## 域开关怎么起作用

`autonomy_modules()` 扫 `autonomy/*/CMakeLists.txt`，为每个域声明 `AUTONOMY_BUILD_<MOD>`，
**缺省 ON**：

```cmake
option(AUTONOMY_BUILD_${_u} "Build autonomy ${_name}" ON)
```

所以 `prediction` 这种只有接口与空目录的域也会被编译——它不在任何裁剪名单里。要裁域有三种办法：

| 办法 | 写法 | 适用 |
|---|---|---|
| 预设 | `--preset autonomy-minimal` | 只要 `common` / `transform` / `vehicle` |
| 单项关 | `-DAUTONOMY_BUILD_PERCEPTION=OFF` | 关一两个 |
| 选子集 | `-DAUTONOMY_BUILD_MODULES="autonomy/map;autonomy/planning"` | 明确列清单 |

第三种走 `cmake/SelectModules.cmake` 的 `autonomy_resolve_modules`。它**自动补齐上游依赖**：
写 `autonomy/control` 会自动带上 `autonomy/map`，写 `autonomy/map` 会带上 `autonomy/transform`，
非 `common` 的域还会自动加 `autonomy/common`。所以不用手写完整链路。

只有两种情况会在配置阶段直接失败：模块名拼错（报 `Unknown build module` 并列出可选值），
以及选 `autonomy/bridge` 但没开 `BUILD_GRPC`（报 `requires BUILD_GRPC=ON`）。

写法是分号分隔、带 `autonomy/` 前缀（CMake 列表的天然分隔符是 `;`，不是逗号）。配置成功时会打印
`Selected projects: ...; autonomy domains: ...`，用这行核对实际选中了什么。列表为空时产物为空、
构建仍然「成功」——这是最容易误判的一条。完整说明见[构建与裁剪](../02_Installation/06_build.md)。

## 编译阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| 语法错误指向 `concept` / `requires` | 编译器过旧 | 换 C++20 编译器 |
| 编译进程被 kill | 内存不足 | 降并行度（`-j` 按内存定，不按核数） |
| 缺头文件 | 前缀路径没进 include | 确认 `AUTONOMY_INSTALL_PREFIX` |
| 生成代码报错 | protoc / grpc 版本不匹配 | 统一版本 |

第二条在高核数机器上照样发生：8 核 16 GB 上 `-j16` 会 OOM。经验值是每核预留 1.5 GB，
大文件编译时更保守。

## 链接阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| undefined reference | 目标没链依赖 | 查 `target_link_libraries` |
| 重复符号 | 同一个符号两处定义 | 去掉重复的源文件或静态库 |
| 链接成功、运行崩 | 库版本不一致 | 统一前缀，不要混 `~/.local` |

第三行说明链接成功不代表可用。符号在，但 ABI 可能不匹配——典型场景是宿主装了一份 glog、
前缀里又装了一份，链接器选了其中一份，运行期加载的是另一份。

:::{note}
**构建日志打印的是库目标名，不是目录名。** `autonomy_transform`、`autonomy_vehicle` 用的是下划线。
按目录名去 grep 日志会找不到。
:::

## 定位顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["首条错误"] --> B["判断阶段"]
  B --> C["查对应表"]
  C --> D["只改一处"]
  D --> E["重配：配置层改动时"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class E entry
  class B,C,D process
  class A failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

改的是 CMake 变量时必须重配；只改源码可以增量编译。混着改会导致「改了没生效」和「生效了但
又引入新错」两种问题同时出现。

## 失效条件

| 条件 | 现象 |
|---|---|
| 只改预设文件不删缓存 | 值没变，构建行为照旧 |
| 用 `release` 预设想跑 autoviz | 编不出来，因为 `BUILD_AUTOVIZ=OFF` |
| `AUTONOMY_BUILD_MODULES` 写错名字 | 配置阶段报 `Unknown build module` |
| 并行度按核数给 | 编译进程被 OOM killer 杀掉 |

## 小结

构建问题先分层：`CMake Error` 是配置、编译器报告是编译、`ld` 是链接。三个预设已覆盖常见组合；
域开关默认全 ON，裁域要显式关或列子集。改 CMake 变量之后必须重配，否则缓存会盖掉你的修改。

## 延伸阅读

- 构建系统：[框架架构](../05_Framework/03_architecture.md)
- 依赖安装：[安装问题](02_installation.md)
- 预设与工具链： [安装章节](../02_Installation/00_guide.md)

接下来读：[运行问题](04_running.md)。
