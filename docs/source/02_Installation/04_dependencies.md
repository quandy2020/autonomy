# 依赖安装

依赖分三层：apt 装工具与系统库、`docker/install/*.sh` 源码装核心 C++ 库、`autolink/thirdparty`
内的 vendored 头文件库。中间那层必须落在同一个前缀（默认 `/usr/local`），否则会出现「同一个 glog
两个实例」这类 ABI 冲突。本页讲清顺序、冲突与两档 profile。

## 问题与适用场景

CMake 侧只声明了四个 `build_depend`（Eigen3、glog、Threads、Ceres），但实际依赖远不止四个：
protobuf、gRPC、OpenCV、BehaviorTree.CPP 等都由 autocmake 的 Find 模块探测。apt 源里的版本往往
偏旧或与 `/usr/local` 下的源码装版本混装，于是需要一套「谁装什么」的明确规则。

| 场景 | 用哪档 profile | 理由 |
|---|---|---|
| 桌面开发、要可视化 | `full` | 额外装 assimp + ogre |
| 板端、无桌面 | `board` | 只装 dockerfile 全序，跳过 GUI |
| 已经装好大部分依赖 | 加 `--skip-installed` | 跳过已完成项，只补缺的 |
| 只想看会装什么 | `--list` | 打印 apt 列表与脚本序列后退出 |

## 三层与安装顺序

![依赖分三层：apt 系统包、源码第三方库、随仓库构建的组件](images/fig_dep_layers.png)

| 层 | 内容 | 安装方式 | 落地位置 |
|---|---|---|---|
| L1 apt | cmake、ninja、gcc、libeigen3、lz4、suitesparse 等 | `apt-get install` | 系统仓库路径 |
| L2 源码装 | gtest → glog → gflags → protobuf → grpc → ceres 等 | `docker/install/*.sh` | `/usr/local`（CMake CONFIG） |
| L3 vendored | fkYAML、CLI11、nlohmann/json | 随源码走，无安装步骤 | `autolink/thirdparty` |

顺序是 L1 → L2：L2 的脚本本身要用 L1 的 cmake/ninja/编译器。`docker/install/` 下有 63 个脚本，
但 profile 只跑其中一个子序列，顺序在 `scripts/install_dependencies.py` 里写死：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["install_gtest.sh"] --> B["install_glog.sh"]
  B --> C["install_gflags.sh"]
  C --> D["install_protobuf.sh"]
  D --> E["install_grpc.sh"]
  E --> F["install_gperftools.sh"]
  F --> G["install_opencv.sh"]
  G --> H["install_ceres_solver.sh"]
  H --> I["install_fbow.sh"]
  I --> J["install_behaviortree_cpp.sh"]
  J --> K["install_python_modules.sh"]
  K --> L["install_ipopt.sh"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,F,G,H,I,J,K,L process
  class B,D data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`full` 在此之后再补 `install_assimp.sh` 与 `install_ogre.sh`——这两个是 autoviz 的渲染依赖，板端
不需要。

## 冲突面

安装 L2 之前，脚本会先 purge 14 个 apt 包：

| 类别 | 包名 |
|---|---|
| glog / gflags | `libgoogle-glog-dev`、`libgoogle-glog0v5`、`libgflags-dev` |
| ceres | `libceres-dev`、`libceres2` |
| json | `nlohmann-json3-dev` |
| gRPC | `libgrpc++-dev`、`libgrpc-dev`、`libgrpc10`、`libgrpc++1` |
| protobuf | `protobuf-compiler`、`protobuf-compiler-grpc`、`libprotobuf-dev`、`libprotoc-dev` |

purge 的理由写在脚本头注释里：这些 apt 包把同名头文件放进 `/usr/include`，与 `/usr/local` 下
源码装的版本形成两个实例，链接期行为取决于搜索顺序。典型症状是运行时报 glog 的符号版本不匹配，
而编译期完全正常。

$$
\text{冲突}\iff \exists\ \text{lib}:\ \text{apt}(\text{lib})\ \wedge\ \text{source}(\text{lib})
$$

还有一条相关约定：不要混用 `~/.local` 与 `/usr/local`。脚本默认前缀是 `/usr/local`，若有人在
`~/.local` 又装了一份，`find_package` 会按 `CMAKE_PREFIX_PATH` 顺序挑一个，结果是「同一台机器
两套依赖」。

## 强制重跑机制

profile 里的脚本分两类：一类「总是重跑」，一类「`--skip-installed` 时跳过」。

| 类别 | 脚本 | 原因 |
|---|---|---|
| 总是重跑 | gtest、glog、gflags、protobuf、grpc | 这五个决定 ABI，必须确认是源码装的那一份 |
| 可跳过 | opencv、gperftools、ipopt | 体积大或可用发行版包替代 |

第二类允许板端复用系统包（例如 jammy 自带的 OpenCV），这正是板端能省下大量编译时间的原因。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["--profile"] --> B["select_lists"]
  B --> C["apt 列表"]
  B --> D["脚本序列"]
  C --> E["purge 冲突包 → apt install"]
  E --> D
  D --> F["docker/install/*.sh"]
  F --> G["/usr/local CONFIG"]
  G --> H["cmake find_package"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,D,G process
  class E failure
  class F,H external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

脚本有三处非完整执行：宿主不是 Ubuntu/Debian 时只告警不退出（此后 apt 步骤要人工核对）；
`--list` 打印清单后退出；`--apt-only` 与 `--thirdparty-only` 各只做一半，用于「只补其中一段」。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--profile {full,board}` | choices，按主机推断 | 选依赖集合 | 板端选 full 会白装 ogre/assimp |
| `--prefix` | str，`/usr/local` | 源码装前缀 | 换 `~/.local` 会与 `/usr/local` 形成两套 |
| `--skip-installed` | flag，关 | 跳过已有产物 | 仍会强制重跑 5 个 ABI 关键库 |
| `--force-thirdparty` | flag，关 | 全部重建，忽略 skip | 构建时间显著拉长 |
| `--apt-only` | flag，关 | 只做 apt 阶段 | 缺源码装依赖时编不过 |
| `--thirdparty-only` | flag，关 | 只做源码装阶段 | 缺 apt 依赖时编不过 |
| `--no-purge-conflicts` | flag，关 | 不清理 apt 冲突包 | 极易出现双 glog |
| `--resume-from <script>` | str，无 | 从某脚本继续 | 脚本名写错直接失败 |
| `--list` / `--dry-run` | flag，关 | 只打印清单 / 只打印命令 | — |
| `--repo-root` | Path，`scripts/` 的上一级 | 仓库根 | 路径错时找不到 `docker/install` |

## 使用指南

先看清单，再执行：

```bash
python3 scripts/install_dependencies.py --profile board --list
python3 scripts/install_dependencies.py --profile board --dry-run   # 打印命令不执行
python3 scripts/install_dependencies.py --profile board
```

桌面上要可视化时：

```bash
python3 scripts/install_dependencies.py --profile full --skip-installed
```

中途失败后从中断处继续：

```bash
python3 scripts/install_dependencies.py --profile full --thirdparty-only \\
  --resume-from install_ceres_solver.sh
```

装完要确认 `/usr/local` 里确实只有一份 glog：

```bash
ls /usr/local/lib/cmake/glog 2>/dev/null && dpkg -l | grep -c 'libgoogle-glog' || true
```

第二条命令输出 0 才是干净状态；非 0 说明 apt 包又回来了（某些依赖会把它当依赖装回来）。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 链接期 glog 符号冲突 | apt 与源码装混用 | 重跑脚本触发 purge |
| `find_package` 找到旧版本 | `CMAKE_PREFIX_PATH` 里有 `~/.local` | 清掉该路径，统一用 `/usr/local` |
| 板端装 ogre 编译失败 | 用了 `full` profile | 改用 `board` |
| 脚本报未知 profile | 传了别的名字 | 只有 `board` 与 `full` |
| 重跑很慢 | 每次都重跑 5 个 ABI 库 | 属设计；它们必须确认 |
| apt 步骤因镜像失败 | 源不可达 | 换源或先 `--thirdparty-only` |

## 小结

依赖三层：apt（工具）、源码装（ABI 关键库，落 `/usr/local`）、vendored（随源码）。顺序 L1→L2，
L2 之前必须 purge 14 个 apt 包，否则同一库两个实例。两档 profile 的差别只在 assimp/ogre，五个 ABI
关键库始终强制重跑。

## 延伸阅读

- 编译开关与预设：[编译与模块化](06_build.md)
- 装完配环境：[环境配置](07_environment.md)
- 系统要求与版本：[系统要求](03_system_requirements.md)
- 容器里怎么做：[Docker 安装](05_docker.md)
