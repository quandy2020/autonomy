# 系统要求

系统要求是硬性的，不满足时不要「先编编看」——失败通常出现在第三方库编译的中途，排查成本远高于
一次环境检查。每条要求下面都注明它在哪里被用到。

## 问题与适用场景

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

## 操作系统与架构

| 项 | 要求 | 依据 |
|---|---|---|
| 发行版 | Ubuntu 22.04（jammy）为基准 | 两套 Dockerfile 的 base 都是 ROS Humble（jammy） |
| 其它 Debian 系 | 可编译 | 依赖脚本检测 `ID=ubuntu`/`ID=debian`，其它发行版只告警 |
| 架构 | x86_64 或 aarch64 | 两套 Dockerfile 分别对应 |
| C 库 | glibc 2.31 及以上 | jammy 为 2.35，二进制约束由 base 镜像给定 |

非 Debian 系发行版可以编译，但依赖脚本里的 apt 步骤要换成等效包：脚本会打印
`this script is designed for Ubuntu/Debian-based systems` 后**继续执行**，此时必须逐项人工核对，
而不是把告警当噪声。

## 编译期要求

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

## 运行期要求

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
而不是处理时刻打戳（细节见[消息集成](../05_Framework/07_commsgs_integration.md)）。

### 端口

| 端口 | 服务 | 开关 |
|---|---|---|
| 5005 | 桥接 gRPC | `bridge.pb.txt` 的 `grpc.port`，默认监听 `127.0.0.1` |
| 9090 | Prometheus 抓取 | `monitor.pb.txt` 的 `prometheus_bind_address` |

9090 这一项有一处容易误解：`monitor.pb.txt` 里 `enable_prometheus: true` 且地址是
`0.0.0.0:9090`，但构建开关 `BUILD_PROMETHEUS` **默认是 OFF**。也就是说「配置里开着、构建里没编」，
端口不会出现。要以指标方式观测，得先用 `-DBUILD_PROMETHEUS=ON` 重新构建。

## 资源建议

以下为建议值（经验值，非实测门槛）：

| 资源 | 建议 | 说明 |
|---|---|---|
| 磁盘（源码 + 单预设构建） | 10 GB 起 | 每个预设一份构建目录，`minimal` 之外另算 |
| 磁盘（第三方前缀 `/usr/local`） | 3 GB 起 | 含 protobuf/gRPC/OpenCV 的编译中间产物 |
| 内存（并行编译） | 每核 2 GB 以上 | 重型模板实例化峰值较高 |
| CPU | 4 核起 | 全量构建与第三方编译的并行度 |

内存不足的典型现象是 `cc1plus` 被杀，构建日志停在某个重型模板文件。处理方式是降低并行度
（`-j4` 而不是 `-j$(nproc)`），而不是加交换分区。

## 数据流与接口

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

## 判据

| 项 | 检查命令 | 期望 |
|---|---|---|
| CMake | `cmake --version` | >= 3.20（建议 3.22） |
| 编译器 | `g++ -std=c++20 -x c++ -E /dev/null` | 无报错 |
| Python | `python3 -V` | ≥ 3.9 |
| 共享内存 | `df -h /dev/shm` | 与 `--shm-size` 一致 |
| 端口占用 | `ss -lntp \| grep 5005` | 空（未被占用） |

## 使用指南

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

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 配置报 CMake 版本不足 | < 3.20 | 升级 CMake，或改用容器（容器内为 3.22.1） |
| `'span' is not a member of 'std'` | 编译器不支持 C++20 | 换 GCC 11+ / Clang 14+ |
| 依赖脚本语法错误 | Python 过旧 | 升到 3.9+ |
| 点云通道失败、小消息正常 | `/dev/shm` 太小 | 容器加 `--shm-size=8g` |
| 9090 端口不存在 | 未编 Prometheus | `-DBUILD_PROMETHEUS=ON` |
| 平台连不上 5005 | 默认只监听回环 | 改 `grpc.host` 并放行端口 |
| 编译被 OOM 终止 | 并行度过高 | 降 `-j` 数值 |

## 小结

编译期三条硬要求：CMake 3.20 起（项目统一装 3.22.1，建议对齐）、C++20 编译器、Ninja。运行期两条容易漏：`/dev/shm` 要放大到
GB 级，Prometheus 端口需要构建开关配合。基准系统是 Ubuntu 22.04，其它 Debian 系可编但要人工核对
apt 包名。

## 延伸阅读

- 依赖怎么装：[依赖安装](04_dependencies.md)
- 编译开关与预设：[编译与模块化](06_build.md)
- 容器运行时参数：[Docker 安装](05_docker.md)
- 通道的三种传输：[通道](../03_Communication/03_channel.md)
