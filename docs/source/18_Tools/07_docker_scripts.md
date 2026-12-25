# Docker 脚本

`docker/` 目录提供三个镜像变体与两个构建脚本，覆盖 x86 开发机、带 GPU 的 Isaac 场景、以及
ARM 板端。本页说明每个变体的 base 镜像、标签如何拼出、以及运行时脚本的真实参数。

## 问题与适用场景

同一份代码要跑在三种完全不同的环境里：开发机（amd64、有桌面）、仿真机（amd64、有 NVIDIA
驱动）、板端（aarch64、无桌面）。差异集中在 base 镜像与依赖安装方式上，业务代码不需要改。
容器化把「依赖」与「代码」分开，代价是镜像体积与 GPU 直通的配置成本。

![三个镜像变体与各自适用的场景](images/fig_docker_variants.png)

| 场景 | 变体 | 说明 |
|---|---|---|
| 开发与调试 | `x86_64` | 带桌面与交叉工具链 |
| Isaac Sim 仿真 | `x86_64.nvidia` | 需要 GPU 与驱动 |
| 板端部署 | `aarch64` | 无桌面，用国内镜像源 |
| 纯算法验证 | 任意 | 关掉可视化与仿真依赖 |

## 三个变体

| 变体 | base 镜像 | 关键点 | 标签 |
|---|---|---|---|
| `x86_64` | `osrf/ros:humble-desktop` | 仅 amd64；附带 aarch64 与 armhf 交叉编译器 | `autonomy.platform.x86_64` |
| `x86_64.nvidia` | `nvcr.io/nvidia/isaac-lab:2.2.0` | Isaac Sim 运行环境 | `autonomy.platform.x86_64.nvidia` |
| `aarch64` | `ros:humble-ros-base`（`BASE_IMAGE` 可覆盖） | 官方 `ros:` 有 arm64 标签 | `autonomy.platform.aarch64` |

第一行的注释写得明确：`osrf/ros:humble-desktop` 只有 amd64，所以 x86 镜像里额外装了
`gcc-11-aarch64-linux-gnu` 与 `gcc-12-arm-linux-gnueabihf`——它同时充当交叉编译环境。

aarch64 变体反过来用 `ros:humble-ros-base`，因为官方 `ros:*` 系列发布了 arm64 标签。它把镜像源
做成构建参数：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `BASE_IMAGE` | docker build-arg，`ros:humble-ros-base` | 换 base 不用改 Dockerfile | 写成私有仓库地址但没登录时拉取失败；环境变量 `AUTONOMY_DOCKER_BASE` 可覆盖 |
| `UBUNTU_PORTS_MIRROR` | docker build-arg，清华 `ubuntu-ports` | arm 端软件源 | 换到不可达源时 apt 卡住 |
| `ROS2_MIRROR` | docker build-arg，清华 `ros2/ubuntu` | ROS 2 软件源 | 同上 |

Dockerfile 的注释说明为什么默认用国内源：容器内 DNS 劫持（`198.18.x` 段）会让
`ports.ubuntu.com` 与部分 HTTP 源不可达。apt 侧还有 `Acquire::Retries "8"` 与 60 秒超时，
属于对抗不稳定网络的常规配置。

## 标签如何拼出

两个构建脚本各自固定标签，不读命令行：

$$
\text{tag}=\begin{cases}
\texttt{autonomy.platform.x86\_64} & \text{x86,不带 } -n\\
\texttt{autonomy.platform.x86\_64.nvidia} & \text{x86,带 } -n\\
\texttt{autonomy.platform.aarch64} & \text{aarch64 脚本}
\end{cases}
$$

这意味着同名镜像会被覆盖。要保留多个版本时，构建后用 `docker tag` 自己加版本后缀，脚本不管
这件事。

## 构建

```bash
python3 docker/build_docker_x86_64.py            # 默认 amd64 开发镜像
python3 docker/build_docker_x86_64.py -n         # 切到 Isaac 变体
python3 docker/build_docker_x86_64.py -c         # 不用缓存，从零重建
python3 docker/build_docker_aarch64.py -f docker/dockerfile/autonomy.aarch64.dockerfile
```

| 脚本 | 参数 | 说明 |
|---|---|---|
| `build_docker_x86_64.py` | `-c/--clean` | 加 `--no-cache` 重建 |
| | `-f/--dockerfile` | 指定 Dockerfile，可选 |
| | `-n/--nvidia` | 用 NVIDIA 变体与对应标签 |
| `build_docker_aarch64.py` | `-c/--clean` | 同上 |
| | `-f/--dockerfile` | **必填**，与 x86 脚本不同 |

两个脚本的参数差别是一处容易踩的坑：aarch64 脚本要求显式给 Dockerfile，x86 脚本不给就按变体
自动选。

## 运行

`run_autonomy.py` 负责把镜像跑起来，参数分三类——选哪个镜像、怎么建容器、挂什么目录：

| 参数 | 类型 | 作用 |
|---|---|---|
| `--profile` | 选择 | 场景档：`webrtc` / `navrl` / `isaac-kit` / `cross` |
| `--list-configs` | 只读 | 列出 `platforms.yaml` 的平台与 profile 后退出 |
| `--platform` | 选择 | 切换架构 |
| `--nvidia` | 开关 | 启用 GPU 直通 |
| `--build` | 开关 | 先构建再运行 |
| `--force-recreate` | 开关 | 强制重建容器 |
| `--as-host-user` | 开关 | 以宿主 UID 运行，避免产物属主为 root |
| `--keep-isaac-entrypoint` | 开关 | 保留 Isaac 镜像自带入口点 |
| `--data-volume` | 挂载 | 数据卷 |
| `--datasets` | 挂载 | 数据集目录 |
| `--publish` | 端口 | 端口映射 |
| `--network` | 网络 | 指定网络模式 |

配置文件是 `docker/config/platforms.yaml`：`platforms` 表决定镜像与架构，`profiles` 表只写与默认
不同的项（端口、环境变量、入口点）。平台与 profile 的组合、每个 profile 的具体内容见
[Docker 安装](../02_Installation/05_docker.md)。

`--as-host-user` 值得单独说明：不加时容器内是 root，编译产物与录制文件都归 root 所有，回到宿主
后无法直接编辑。长期开发应始终带上它。

`--keep-isaac-entrypoint` 只对 NVIDIA 变体有意义。Isaac 镜像自带入口点用于准备渲染环境，
常规覆盖会破坏它，需要保留时显式打开。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[dockerfile/*.dockerfile] --> B[build_docker_*.py]
  B --> C[本地镜像 autonomy.platform.*]
  C --> D[run_autonomy.py]
  D --> E[容器：构建 / 运行 / 可视化]
  E --> F[--datasets / --data-volume 挂载]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D,E,F process
  class C data
  class A,B external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

容器内不需要安装宿主机的依赖：编译工具链、Python 环境、仿真运行时都在镜像里。宿主机只需要
Docker（与 NVIDIA 驱动）。

## 使用指南

第一次跑通的最小路径：

```bash
python3 docker/build_docker_x86_64.py
python3 docker/run_autonomy.py --list-configs
python3 docker/run_autonomy.py --platform x86_64 --as-host-user
```

带数据集与端口映射：

```bash
python3 docker/run_autonomy.py --platform x86_64 --as-host-user \\
  --datasets /data/datasets --publish 5005:5005
```

`--publish 5005:5005` 是把桥接端口暴露出去的最小配置，对应 `bridge.pb.txt` 里的 `port: 5005`。
容器内的 `host` 若仍是 `127.0.0.1`，映射出去也连不上，需要同时把 `host` 改成监听地址。

判断镜像是否可用，不进容器也能查：

```bash
docker images | grep autonomy.platform
docker run --rm autonomy.platform.x86_64 ls /opt 2>/dev/null | head
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 构建卡在 apt | 软件源不可达 | aarch64 用 `UBUNTU_PORTS_MIRROR` 换源 |
| `-n` 构建失败 | 缺 NVIDIA 驱动或 token | 先装驱动，再确认 `nvcr.io` 可访问 |
| 容器内无 GPU | 运行时没加 `--nvidia` | 构建与运行两处都要开 |
| 产物属主是 root | 没加 `--as-host-user` | 加上并重建容器 |
| Isaac 起不来 | 入口点被覆盖 | 加 `--keep-isaac-entrypoint` |
| 桥接端口连不上 | 容器内 `host` 仍是回环 | 改配置为监听地址 |
| aarch64 脚本报缺参数 | `-f` 是必填 | 显式给 Dockerfile 路径 |
| 同名镜像被覆盖 | 标签由脚本固定 | 构建后自行 `docker tag` 加版本 |

## 小结

三个变体的差别在 base 镜像：x86 用 desktop 并兼作交叉编译环境，NVIDIA 用 Isaac Lab，aarch64
用官方 arm64 base 并走国内源。标签由脚本写死，构建脚本的参数差别（aarch64 的 `-f` 必填）与
运行脚本的 `--as-host-user`、`--nvidia` 是最容易漏的三处。

## 延伸阅读

- 安装步骤与依赖：[安装概览](../02_Installation/01_overview.md)
- 交叉编译与板端：[嵌入式板端](../02_Installation/09_embedded_board.md)
- 桥接端口与监听地址：[桥接参数](../15_Bridge/01_options.md)

接下来读：[数据集发布](08_datasets.md)。
