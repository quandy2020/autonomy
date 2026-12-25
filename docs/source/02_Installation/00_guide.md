# 安装与构建指南

安装这件事在本仓库里不是「跑一条命令」，而是一次**依赖分层的对齐**：系统包、第三方前缀、
CMake 配置、运行时环境四层必须指向同一个位置。四层里任何一层错位，症状都会推迟到编译
或运行时才出现，而且看起来与安装无关。

本章给出三条路径与四个阶段的判定方法，后面每一页只展开其中一个阶段。

## 本章解决什么

三类读者带着不同的问题进来：

| 你手上的问题 | 读哪一页 |
|---|---|
| 第一次接触仓库，想在本机跑起来：一条能复现的最短路径 | 快速安装 |
| 已有依赖，只想编某几个域：开关语义与增量构建 | 编译与模块化 |
| 要交付到 ARM 板卡：交叉工具链、NFS 禁忌、版本对齐 | 嵌入式板端 |
| 要批量发布与运维多台机器：`deploy.sh` 的十二种模式、锁与回滚 | [批量部署与运维](10_ansible_ops.md) |

四类失败最常见，且都能在这一章找到对应页：

1. 依赖装进了 `~/.local`，CMake 却从 `/usr/local` 找，于是「明明装了却找不到」。
2. 系统 apt 装了 `libgoogle-glog-dev`，与源码编译的 glog 抢 ABI，程序启动即崩溃。
3. 域开关关掉了依赖项，CMake 在 configure 阶段直接 FATAL。
4. 编译成功，运行时找不到 `libautolink.so`，因为没 source 环境脚本。

## 三条路径怎么选

![三条安装路径与四个阶段](images/fig_install_paths.png)

左列回答「依赖从哪来」，右列回答「阶段走到哪一步」。三条路径在右列的四个阶段上完全
一致，差别只在第一阶段与第二阶段由谁提供：镜像自带、脚本装、还是交叉工具链的 sysroot。

路径对比：

| 维度 | 本机脚本 | Docker | 板端交叉 |
|---|---|---|---|
| 首次耗时 | 40–90 分钟（含第三方源码编译） | 20–40 分钟（一次构建镜像） | 60 分钟以上 |
| 可复现性 | 依赖宿主发行版 | 高，镜像即基线 | 中，取决于工具链版本 |
| 适合场景 | 日常开发、调算法 | CI、交付验收、多人一致环境 | 产品上车 |
| 主要风险 | 前缀混用、apt 与源码 ABI 冲突 | 挂载与共享内存参数 | 工具链与板端 glibc 不匹配 |

## 四个阶段

安装是一条从上到下的流水线，每个阶段有明确的验收物：

| 阶段 | 做什么 | 验收物 | 详见 |
|---|---|---|---|
| 系统包 | apt 安装编译器、构建工具与基础库 | `cmake --version`、`ninja --version` 正常 | [系统要求](03_system_requirements.md) |
| 第三方前缀 | 源码编译 protobuf、gRPC、Ceres 等到单一前缀 | 前缀下存在 `lib/cmake/*Config.cmake` | [依赖安装](04_dependencies.md) |
| 配置与构建 | 选 preset、开域开关、生成产物 | `build/<preset>/lib` 与 `bin` 有产物 | [编译与模块化](06_build.md) |
| 环境注入 | source 环境脚本，让二进制与库可见 | `which autolink` 指向产物目录 | [环境配置](07_environment.md) |

阶段之间不要跳步。最常见的错误是「编译失败就换编译选项」，而根因在上一阶段的前缀。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["快速安装"] --> B["环境配置"]
  B --> C["编译与模块化（按需裁剪）"]
  B --> D["依赖安装"]
  C --> E["嵌入式板端"]
  D --> E
  E --> F["故障排查"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C,D,E process
  class F failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次装只用「快速安装」一条命令跑到底；要交付到板卡时先读「嵌入式板端」，再回来看依赖前缀；
卡住直接进「故障排查」，按报错文本定位到四阶段中的某一段。

## 常见误区

**误区一：把 `sudo make install` 当成必要的最后一步。**
源码树里构建完即可直接运行，只要 source 环境脚本。安装到前缀只在打包、交付、或给其他
工程做 `find_package` 时才需要。

**误区二：依赖能用 apt 就用 apt。**
本仓库对 protobuf、gRPC、glog、gflags、Ceres 有明确版本要求，apt 版本常常过旧或过新。
依赖脚本会主动清掉冲突的 apt 包，再从前缀编译，见依赖安装页的「单前缀规则」。

**误区三：preset 只是省事。**
preset 固化了开关组合，是团队之间对齐「什么算一套完整构建」的手段。手写 `cmake` 参数
容易漏项，例如忘记关可视化导致板端拉入 Ogre 依赖。

**误区四：环境脚本可以只 source 一次、永久有效。**
它只作用于当前 shell。新开终端、切换构建目录、切换安装前缀，都必须重新 source，且要
重新确认 `AUTONOMY_BUILD_DIR`。

## 自检清单

装完之后逐条确认，任何一条不满足都会在后面变成难查的故障：

- [ ] `cmake --version` 不低于 3.22，且 `ninja --version` 可用
- [ ] 第三方前缀（默认 `/usr/local`）下能列出 `protobuf`、`glog`、`Ceres` 的 CMake 配置
- [ ] 系统里没有与源码版本冲突的 apt `glog`、`gflags`、`protobuf`、`grpc`
- [ ] `build/<preset>/lib` 有 `libautolink` 与 `libautonomy_*`
- [ ] `build/<preset>/bin` 有 `autolink` 与至少一个 `autonomy.<domain>`
- [ ] 新开终端 source 后 `which autolink` 指向该目录
- [ ] `autolink --help` 能打印子命令列表

## 小结

安装的本质是让四层指向同一个前缀，并让环境脚本把该前缀注入当前 shell。判断自己卡在
哪一层，比记住命令更重要：报「找不到包」是第二阶段，报「依赖 FATAL」是第三阶段，
报「找不到库」是第四阶段。

## 延伸阅读

- 想理解分层模型： [安装概览](01_overview.md)
- 想直接跑通：[快速安装](02_quickstart.md)
- 出错查表：[安装故障排查](08_troubleshooting.md)
- 用容器装：[Docker 安装](05_docker.md)
- 交付到板卡：[嵌入式板端](09_embedded_board.md)
- 下一章：[Communication 通信框架](../03_Communication/00_guide.md)
