# 系统要求与依赖

系统要求是硬性的，依赖装法是易错的。两件事一起看：先确认机器够不够，再按顺序把三层依赖装到同一个前缀。

系统要求是硬性的，不满足时不要「先编编看」——失败通常出现在第三方库编译的中途，排查成本远高于
一次环境检查。每条要求下面都注明它在哪里被用到。

## 系统要求

### 问题与适用场景

整套工程的要求可以分成「编译期」与「运行期」两类，来源不同：编译期要求写在各层 `CMakeLists.txt`
与 `CMakePresets.json` 里，运行期要求来自进程实际用到的系统能力（共享内存、时钟、网络端口）。
两类混在一起看，会出现「编译器够了但跑不起来」这种误判。

| 类别 | 关键项 | 不满足时的表现 |
|---|---|---|
| 编译期 | CMake 3.20+（项目装 3.22.1）、C++20 编译器、Ninja | 配置阶段直接报错 |
| 编译期 | Python 3（依赖脚本与工具） | 依赖脚本语法错误 |
| 运行期 | 大容量 `/dev/shm` | 大包通道映射失败 |
| 运行期 | 单调时钟与 futex | 等待与超时行为异常 |
| 网络 | 5005（桥接）、可选 9090 | 平台连不上或指标抓不到 |

![两条要求链：左链断了 configure 失败，右链断了要到收发点云才报错](images/fig_req_chain.png)

左链任一环断了，configure 就直接失败，错误信息指向具体缺的那一项；右链断了则进程能启动、能发小消息，直到真正收发点云才报错。

### 操作系统与架构

| 项 | 要求 | 依据 |
|---|---|---|
| 发行版 | Ubuntu 22.04（jammy）为基准 | 两套 Dockerfile 的 base 都是 ROS Humble（jammy） |
| 其它 Debian 系 | 可编译 | 依赖脚本检测 `ID=ubuntu`/`ID=debian`，其它发行版只告警 |
| 架构 | x86_64 或 aarch64 | 两套 Dockerfile 分别对应 |
| C 库 | glibc 2.31 及以上 | jammy 为 2.35，二进制约束由 base 镜像给定 |

非 Debian 系发行版可以编译，但依赖脚本里的 apt 步骤要换成等效包：脚本会打印
`this script is designed for Ubuntu/Debian-based systems` 后**继续执行**，此时必须逐项人工核对，
而不是把告警当噪声。

### 编译期要求

| 工具 | 最低版本 | 依据 | 检查命令 |
|---|---|---|---|
| CMake | 3.20（建议 3.22+） | 根 `CMakeLists.txt` 与 `autocmake` 都写 `3.20`；项目安装脚本固定装 3.22.1 | `cmake --version` |
| Ninja | 任意近期版本 | 三个预设的 `generator` 都是 Ninja | `ninja --version` |
| C++ 编译器 | 支持 C++20 | `CMAKE_CXX_STANDARD 20` 且 `CXX_EXTENSIONS OFF` | `g++ --version` |
| Python | 3.9 及以上 | 依赖脚本与工具使用 `pathlib`、`from __future__ import annotations`；容器内为 3.10 | `python3 --version` |
| Git | 2.25 及以上 | 浅克隆与子模块 | `git --version` |

编译器版本不够时，报错不会说「版本太低」，而是指向某个新特性：

```text
error: 'span' is not a member of 'std'
```

看到这类错误先查版本，再怀疑代码。`CMAKE_CXX_EXTENSIONS OFF` 还意味着 `-std=c++20` 是严格的，
不依赖 GNU 扩展。

### 运行期要求

### 共享内存

autolink 的同机跨进程路径走共享内存，容器默认 `/dev/shm` 只有 64 MB，远不够大包通道。运行容器
时必须显式放大：

```bash
docker run --ipc=private --shm-size=8g <image>
```

| 现象 | 原因 |
|---|---|
| 小消息正常、点云失败 | `/dev/shm` 不足，块分配失败 |
| 启动即报映射失败 | 同上 |

验证方式是在容器内看容量：

```bash
df -h /dev/shm
```

### 时钟

工程同时用两种时钟：`steady_clock` 用于超时与丢帧判定，消息时间戳用「秒 + 纳秒」的整数值。
系统时间被 NTP 大幅回拨时，前者不受影响，后者会出现时间戳倒退——这也是为什么通道层用采集时刻
而不是处理时刻打戳（细节见[消息集成](../05_automsgs/09_commsgs_integration.md)）。

### 端口

| 端口 | 服务 | 开关 |
|---|---|---|
| 5005 | 桥接 gRPC | `bridge.pb.txt` 的 `grpc.port`，默认监听 `127.0.0.1` |
| 9090 | Prometheus 抓取 | `monitor.pb.txt` 的 `prometheus_bind_address` |

9090 这一项有一处容易误解：`monitor.pb.txt` 里 `enable_prometheus: true` 且地址是
`0.0.0.0:9090`，但构建开关 `BUILD_PROMETHEUS` **默认是 OFF**。也就是说「配置里开着、构建里没编」，
端口不会出现。要以指标方式观测，得先用 `-DBUILD_PROMETHEUS=ON` 重新构建。

### 资源建议

以下为建议值（经验值，非实测门槛）：

| 资源 | 建议 | 说明 |
|---|---|---|
| 磁盘（源码 + 单预设构建） | 10 GB 起 | 每个预设一份构建目录，`minimal` 之外另算 |
| 磁盘（第三方前缀 `/usr/local`） | 3 GB 起 | 含 protobuf/gRPC/OpenCV 的编译中间产物 |
| 内存（并行编译） | 每核 2 GB 以上 | 重型模板实例化峰值较高 |
| CPU | 4 核起 | 全量构建与第三方编译的并行度 |

内存不足的典型现象是 `cc1plus` 被杀，构建日志停在某个重型模板文件。处理方式是降低并行度
（`-j4` 而不是 `-j$(nproc)`），而不是加交换分区。

### 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["环境检查"] --> B(["CMake ≥ 3.20？"])
  B -->|否| Z["配置失败"]
  B -->|是| C(["C++20 编译器？"])
  C -->|否| Z
  C -->|是| D["依赖安装"]
  D --> E["构建"]
  E --> F(["/dev/shm 足够？"])
  F -->|否| Y["运行期映射失败"]
  F -->|是| G["端口与时钟检查"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,D,E,G process
  class B,C,F decision
  class Z,Y failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 判据

| 项 | 检查命令 | 期望 |
|---|---|---|
| CMake | `cmake --version` | >= 3.20（建议 3.22） |
| 编译器 | `g++ -std=c++20 -x c++ -E /dev/null` | 无报错 |
| Python | `python3 -V` | ≥ 3.9 |
| 共享内存 | `df -h /dev/shm` | 与 `--shm-size` 一致 |
| 端口占用 | `ss -lntp \| grep 5005` | 空（未被占用） |

### 使用指南

一次跑完五项检查：

```bash
cmake --version | head -1
g++ --version | head -1
python3 -V
df -h /dev/shm | tail -1
ss -lntp 2>/dev/null | grep -E ':5005|:9090' || echo 'ports free'
```

五项都过再装依赖。若第 1、2 项版本不足，先在系统层面升级（不要试图用 `update-alternatives` 指到
一个更老的编译器后继续）。

### 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 配置报 CMake 版本不足 | < 3.20 | 升级 CMake，或改用容器（容器内为 3.22.1） |
| `'span' is not a member of 'std'` | 编译器不支持 C++20 | 换 GCC 11+ / Clang 14+ |
| 依赖脚本语法错误 | Python 过旧 | 升到 3.9+ |
| 点云通道失败、小消息正常 | `/dev/shm` 太小 | 容器加 `--shm-size=8g` |
| 9090 端口不存在 | 未编 Prometheus | `-DBUILD_PROMETHEUS=ON` |
| 平台连不上 5005 | 默认只监听回环 | 改 `grpc.host` 并放行端口 |
| 编译被 OOM 终止 | 并行度过高 | 降 `-j` 数值 |

依赖分三层：apt 装工具与系统库、`docker/install/*.sh` 源码装核心 C++ 库、`autolink/thirdparty`
内的 vendored 头文件库。中间那层必须落在同一个前缀（默认 `/usr/local`），否则会出现「同一个 glog
两个实例」这类 ABI 冲突。本页讲清顺序、冲突与两档 profile。

## 依赖安装

### 什么时候装依赖

CMake 侧只声明了四个 `build_depend`（Eigen3、glog、Threads、Ceres），但实际依赖远不止四个：
protobuf、gRPC、OpenCV、BehaviorTree.CPP 等都由 autocmake 的 Find 模块探测。apt 源里的版本往往
偏旧或与 `/usr/local` 下的源码装版本混装，于是需要一套「谁装什么」的明确规则。

| 场景 | 用哪档 profile | 理由 |
|---|---|---|
| 桌面开发、要可视化 | `full` | 额外装 assimp + ogre |
| 板端、无桌面 | `board` | 只装 dockerfile 全序，跳过 GUI |
| 已经装好大部分依赖 | 加 `--skip-installed` | 跳过已完成项，只补缺的 |
| 只想看会装什么 | `--list` | 打印 apt 列表与脚本序列后退出 |

### 三层与安装顺序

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

### 冲突面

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

### 强制重跑机制

profile 里的脚本分两类：一类「总是重跑」，一类「`--skip-installed` 时跳过」。

| 类别 | 脚本 | 原因 |
|---|---|---|
| 总是重跑 | gtest、glog、gflags、protobuf、grpc | 这五个决定 ABI，必须确认是源码装的那一份 |
| 可跳过 | opencv、gperftools、ipopt | 体积大或可用发行版包替代 |

第二类允许板端复用系统包（例如 jammy 自带的 OpenCV），这正是板端能省下大量编译时间的原因。

### 依赖落在哪三层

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

### 安装脚本的开关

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

### 安装与验证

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

### 装错的表现

| 现象 | 原因 | 处理 |
|---|---|---|
| 链接期 glog 符号冲突 | apt 与源码装混用 | 重跑脚本触发 purge |
| `find_package` 找到旧版本 | `CMAKE_PREFIX_PATH` 里有 `~/.local` | 清掉该路径，统一用 `/usr/local` |
| 板端装 ogre 编译失败 | 用了 `full` profile | 改用 `board` |
| 脚本报未知 profile | 传了别的名字 | 只有 `board` 与 `full` |
| 重跑很慢 | 每次都重跑 5 个 ABI 库 | 属设计；它们必须确认 |
| apt 步骤因镜像失败 | 源不可达 | 换源或先 `--thirdparty-only` |
