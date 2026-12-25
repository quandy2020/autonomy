# 安装总体模型

安装可以概括成一个模型：**四层 + 单前缀 + 两次注入**。记住它，任何安装报错都能归到某一层，
而不是靠猜。

## 问题与适用场景

安装报错最麻烦的地方是**报错位置不等于出错位置**：`Could NOT find Protobuf` 出现在 configure 阶段，
但真正缺的是前缀层；`error while loading shared libraries` 出现在启动时，缺的是会话层的路径。按
「层」而不是按「报错文字」归类，才能一次改对地方。

| 场景 | 看哪一层 | 典型现象 |
|---|---|---|
| 首次搭环境 | 系统层 → 前缀层 | 编译器缺失、`Could NOT find` |
| 换机器重建 | 前缀层 → 工程层 | 依赖版本不一致、产物缺失 |
| 装完命令找不到 | 会话层 | `command not found` |
| 命令在但起不来 | 运行期依赖 | `loading shared libraries` |
| 想换目录/换版本 | 前缀层 | 两套同名库并存 |

## 四层结构

![安装的四层与两次注入](images/fig_install_layers.png)

| 层 | 内容 | 被谁查找 | 出错症状 |
|---|---|---|---|
| 系统层 | apt：编译器、CMake 3.22.1、Ninja、基础库 | 编译期与运行期，走系统默认路径 | 编译器缺失、`ninja` 不在 `PATH` |
| 前缀层 | `/usr/local`：protobuf、gRPC、glog、gflags、Ceres、BehaviorTree.CPP | CMake，走 `CMAKE_PREFIX_PATH` 与 `*Config.cmake` | `Could NOT find …` |
| 工程层 | `build/<preset>/lib` 与 `bin`：本仓库的库、可执行文件、生成的 proto 代码 | 运行期，走 `PATH` 与 `LD_LIBRARY_PATH` | `loading shared libraries` |
| 会话层 | 当前 shell 的 `PATH`、`LD_LIBRARY_PATH`、`AUTONOMY_*` | 上述所有 | 新开终端失效、指向旧构建 |

层与层之间只有「查找路径」这一种关系：上层通过标准查找机制发现下层，不直接引用下层的绝对路径。
跨层直连（例如把某个源码目录塞进 `LD_LIBRARY_PATH`）会制造不可回滚的混合状态。

## 为什么要单一前缀

本仓库要求 protobuf、gRPC、glog、gflags、Ceres、BehaviorTree.CPP 全部装在**同一个前缀**（默认
`/usr/local`），理由有三条：

| 理由 | 机制 | 违反后的表现 |
|---|---|---|
| ABI 一致 | 同一库的 apt 版与源码版符号布局可能不同（如 glog 0.4 与 0.6） | 桌面链接成功、目标机或运行期失败 |
| 查找顺序可预测 | `find_package` 先看 `CMAKE_PREFIX_PATH`，再看系统路径 | 选中哪个版本取决于调用方，而不取决于意图 |
| 可回滚 | 单一前缀能整体打包、替换、删除 | 分散在 `~/.local` 与 `/usr/local` 时只能重装 |

依赖脚本据此强制了一件事：安装前清理与源码装冲突的 apt 包（glog、gflags、ceres、protobuf、gRPC
的开发包），再从前缀编译。`--no-purge-conflicts` 可以跳过清理，但那等于放弃上面三条保证。

## 两次注入

「注入」指把某一层的路径告诉会话。整个安装过程只有两次：

| 注入 | 时机 | 载体 | 失败后果 |
|---|---|---|---|
| 前缀注入 | 依赖装完之后 | preset 的 `CMAKE_PREFIX_PATH`，或手工 `-D` | CMake 找不到第三方 |
| 产物注入 | 构建完成之后 | `scripts/setup_environment.bash` 或安装树的 `setup.bash` | 命令与库找不到 |

第二次注入是幂等的：已存在的目录不会被重复前置，所以重复 `source` 不会让 `PATH` 越写越长。

## 产物布局

preset 决定构建目录，产物按固定约定落位：

| 产物 | 位置 | 说明 |
|---|---|---|
| 库 | `build/<preset>/lib` | `autonomy_<domain>` 与别名 `autonomy::<domain>` |
| 可执行文件 | `build/<preset>/bin` | `autonomy.<domain>`，如 `autonomy.planning` |
| 生成的 proto 代码 | 构建树内 | 由 `autonomy_add_proto()` 汇总成 `autonomy_proto` |
| 安装树 | `<prefix>/share/autonomy/<域>/conf` | 配置随包安装，供五道闸查找 |

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[apt: 编译器 / CMake / Ninja] --> B[源码装: /usr/local]
  B -->|注入 1: CMAKE_PREFIX_PATH| C[configure]
  C --> D[build/预设目录/lib 与 bin]
  D -->|注入 2: setup 脚本| E[当前 shell]
  E --> F[autonomy.planning 等进程]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,D,E,F process
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `CMAKE_PREFIX_PATH` | CMake 变量（分号分隔路径），空 | 前缀层查找入口 | 找不到 protobuf/gRPC |
| `CMAKE_BUILD_TYPE` | CMake STRING，未设时强制 `Release` | 优化级别 | 空类型时优化为 0，编译与运行都慢 |
| `AUTONOMY_INSTALL_PREFIX` | 环境变量（路径），自动推断 | 安装前缀 | 与 `~/.local` 混用时出现两套依赖 |
| `BUILD_<FEATURE>` | CMake BOOL option，见编译章节 | 是否编周边 | 关掉 `BUILD_GRPC` 就没有 `autonomy.bridge` |

## 使用指南

按层自检，四条命令覆盖四层：

```bash
cmake --version | head -1                 # 系统层
ls /usr/local/lib/cmake | head -3         # 前缀层
ls build/release/lib | head -3            # 工程层
which -a autonomy.planning                # 会话层
```

四条都过，安装就是成功的；后续问题属于运行期（见[运行指南](../04_Running/00_guide.md)）。

## 失败模式

| 现象 | 层 | 处理 |
|---|---|---|
| `Could NOT find Ceres` | 前缀层 | 检查安装顺序：Ceres 依赖 gflags 与 glog |
| 前缀里出现两套同名库 | 前缀层 | 统一前缀，`--force-thirdparty` 重建 |
| 产物在但命令找不到 | 会话层 | 重新 source 环境脚本 |
| `loading shared libraries` | 工程层/会话层 | 检查 `LD_LIBRARY_PATH` 与安装前缀 |
| 桌面能编、板端跑不起来 | 前缀层（ABI） | 用与板端同源的 sysroot 交叉编译 |

## 小结

安装分四层：系统（apt）、前缀（`/usr/local`）、工程（`build/<preset>`）、会话（shell 变量）。层间只有
查找路径这一种关系，注入点只有两处。单一前缀的三条理由——ABI 一致、查找顺序可预测、可回滚——
解释了为什么依赖脚本要先清理冲突的 apt 包。

## 延伸阅读

- 依赖三层与 purge 清单：[依赖安装](04_dependencies.md)
- 编译开关与三个预设：[编译与模块化](06_build.md)
- 环境变量与布局判定：[环境配置](07_environment.md)
- 按阶段定位故障：[安装故障排查](08_troubleshooting.md)

接下来读：[快速安装](02_quickstart.md)。
