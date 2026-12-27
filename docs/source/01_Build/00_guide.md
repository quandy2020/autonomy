# 安装与构建指南

安装这件事在本仓库里不是「跑一条命令」，而是一次**依赖分层的对齐**：系统包、第三方前缀、
CMake 配置、运行时环境四层必须指向同一个位置。四层里任何一层错位，症状都会推迟到编译
或运行时才出现，而且看起来与安装无关。

本章给出三条路径与四个阶段的判定方法，后面每一页只展开其中一个阶段。

## 本章解决什么

三类读者带着不同的问题进来：

| 你手上的问题 | 读哪一页 |
|---|---|
| 第一次接触仓库，想在本机跑起来 | [快速安装](02_quickstart.md) |
| 机器够不够、依赖怎么装 | [系统要求与依赖](03_requirements_deps.md) |
| 只想编某几个域，开关怎么开 | [编译与模块化](04_build.md) |
| 产物装好了却找不到命令 | [环境变量与容器安装](05_environment_docker.md) |
| 要交付到 ARM 板卡或批量发多台 | [板端与批量部署](06_embedded_ops.md) |
| 报错信息看不懂 | [安装故障排查](07_troubleshooting.md) |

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
| 系统包与第三方前缀 | apt 装工具，源码编译 protobuf、gRPC、Ceres 到单一前缀 | `cmake --version` 正常，前缀下有 `lib/cmake/*Config.cmake` | [系统要求与依赖](03_requirements_deps.md) |
| 配置与构建 | 选 preset、开域开关、生成产物 | `build/<preset>/lib` 与 `bin` 有产物 | [编译与模块化](04_build.md) |
| 环境注入 | source 环境脚本，让二进制与库可见 | `which autolink` 指向产物目录 | [环境变量与容器安装](05_environment_docker.md) |

阶段之间不要跳步。最常见的错误是「编译失败就换编译选项」，而根因在上一阶段的前缀。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["安装总体模型"] --> B["快速安装"]
  B --> C["系统要求与依赖"]
  C --> D["编译与模块化"]
  D --> E["环境变量与容器安装"]
  E --> F["板端与批量部署"]
  F --> G["安装故障排查"]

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

第一次装按顺序走一遍；要交付到板卡时先读「板端与批量部署」，再回来看依赖前缀；
卡住直接进「安装故障排查」，按报错文本定位到四阶段中的某一段。

本章其余页面：[安装总体模型](01_overview.md)。
