# 环境变量与容器安装

两种交付形态，一套环境判断：源码树里构建，或容器里装好依赖。两者都要把产物放回当前 shell 或容器里可见的位置。

环境脚本把「构建了什么」变成「当前 shell 能用什么」。它只做四件事：判断布局、导出变量、把 bin/lib
前置进搜索路径、顺带创建用户目录。做错的表现都很像——命令存在却执行失败，或执行的是旧版本。

## 环境脚本

### 问题与适用场景

同一份脚本要同时服务两种情形：直接在源码树里构建（产物在 `build/<preset>/bin`），以及 `cmake --install`
之后（产物在 `<prefix>/bin`）。两者的 PATH 目标完全不同，混在一起会让「源码构建的旧二进制盖住
安装的新二进制」。脚本用「自己所在位置」判断布局，从而给出确定的答案。

| 场景 | 用哪个脚本 | 布局 |
|---|---|---|
| 在仓库里开发 | `source scripts/setup_environment.bash` | `source` |
| 安装后使用 | `source <prefix>/share/autonomy/setup.bash` | `install` |
| 同一 shell 里切换 | 先 install 版，再 source 一次即可 | 脚本会清理残留的 `build/bin` |
| CI 脚本 | 加 `AUTONOMY_SETUP_QUIET=1` | 不打印摘要 |

### 布局判定

![脚本按自身路径定位仓库，不依赖任何环境变量](images/fig_env_resolve.png)

判定只看脚本自己的路径，不看任何环境变量：

$$
\text{layout}=\begin{cases}
\text{install} & \text{目录名为 autonomy 且父目录为 share}\\
\text{source} & \text{其余}
\end{cases}
$$

对应的两条路径是 `<prefix>/share/autonomy/setup.bash` 与 `<repo>/scripts/setup_environment.bash`。
这条判定是硬编码的：把脚本拷到别处再 source 会被当成源码树。

| 布局 | `AUTONOMY_BUILD_DIR` | bin 候选 | lib 候选 |
|---|---|---|---|
| `source` | `$ROOT/build`（可覆盖） | `build/bin`、`build/autonomy/bin` | 对应 lib |
| `install` | 强制置空 | 只有 `<prefix>/bin` | 只有 `<prefix>/lib` |

`install` 布局会把 `AUTONOMY_BUILD_DIR` 清空并 unset，同时从 `PATH` 里剔除所有 `*/build/bin` 与
`*/build/autonomy/bin` 条目——这就是「装了新版却仍在跑旧二进制」的根治手段。

### 四个变量

| 变量 | 取值 | 谁读它 |
|---|---|---|
| `AUTONOMY_ROOT` | 布局根 | 脚本内部、`AUTONOMY_ENV` |
| `AUTONOMY_PATH` | 有 `AUTONOMY_INSTALL_PREFIX` 时取它，否则取 `AUTONOMY_ROOT` | `LoadModuleConf` 的 `AutonomyWorkRoot()` |
| `AUTONOMY_BUILD_DIR` | `source` 布局下 `$ROOT/build` | bin/lib 候选 |
| `AUTONOMY_PREFIX` | 等于 `AUTONOMY_PATH` | 旧脚本兼容 |

`AUTONOMY_PATH` 是配置查找五道闸里最后一段的起点：`AutonomyWorkRoot()` 先看这个变量，没有再退到
可执行文件的安装前缀，最后才退到编译期写入的目录。因此在源码树下 source 之后，配置文件会从
`$ROOT/autonomy/<模块>/conf/` 命中。

### 还有一个副作用

脚本会创建用户目录，这一步容易被忽略但确实发生：

```bash
mkdir -p "${AUTONOMY_CONFIG_DIR}" \\
  "${HOME}/.autonomy"/{maps,models,records,artifacts,cache,runtime}
```

也就是每次 source 都会确保 `~/.autonomy/` 下六个子目录存在。`AUTONOMY_CONFIG_DIR` 默认
`~/.autonomy/config`，它是配置查找的第 4 道闸。想验证这一点，删掉其中一个目录再 source 一次即可。

### 路径前置而非追加

脚本用的是「已存在则跳过、否则前置」的做法：

$$
\text{PATH}\leftarrow\begin{cases}
\text{PATH} & \text{dir}\in\text{PATH}\\
\text{dir}:\text{PATH} & \text{否则}
\end{cases}
$$

前置的原因是要让当前构建优先于系统里的同名旧版本；幂等（已存在不加）的原因是重复 source 不能
把 PATH 越堆越长。两者合起来解释了为什么「切换构建目录」需要重新开一个 shell 或用 install 布局。

### 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[source setup] --> B{路径含 share/autonomy?}
  B -->|是| C[install 布局]
  B -->|否| D[source 布局]
  C --> E[AUTONOMY_PATH = prefix]
  D --> F[AUTONOMY_PATH = repo root]
  E --> G[PATH += prefix/bin]
  F --> H[PATH += build/bin]
  G --> I[mkdir ~/.autonomy/*]
  H --> I
  I --> J[可选 ROS overlay]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,D,I process
  class E,F,G,H data
  class B decision
  class J external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`AUTONOMY_SETUP_ROS=1` 时会尝试 source `/opt/ros/*/setup.bash`。这一步是可选的：本栈核心不依赖
ROS，只在需要与 ROS 生态互通时才打开。

### 参数

| 变量 | 默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `AUTONOMY_BUILD_DIR` | `$ROOT/build` | 构建产物目录 | 用预设时产物在 `build/<preset>`，不设就指向空目录 |
| `AUTONOMY_INSTALL_PREFIX` | 自动推断 | 安装前缀 | 与 `~/.local` 混用会出现两套依赖 |
| `AUTONOMY_CONFIG_DIR` | `~/.autonomy/config` | 用户配置根 | 指错时第 4 道闸命中别处 |
| `AUTONOMY_SETUP_QUIET` | `0` | `1` 时不打印摘要 | — |
| `AUTONOMY_SETUP_ROS` | `0` | `1` 时叠加 ROS 环境 | 无 ROS 时会告警 |

`AUTONOMY_BUILD_DIR` 是最常被忽略的一个：用 `cmake --preset release` 时产物在 `build/release`，
而脚本默认找 `build`，两者不同。用预设构建时应当显式指定：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
```

### 使用指南

源码树开发：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
```

安装后使用（推荐，路径稳定）：

```bash
source /usr/local/share/autonomy/setup.bash
```

确认当前 shell 指向哪套：

```bash
which autonomy.planning          # 应当是期望的那一份
python3 -c "import os; print(os.environ['AUTONOMY_PATH'])"
```

第一条命令输出 `build/.../bin/autonomy.planning` 说明是源码布局；输出 `/usr/local/bin/...` 说明是
install 布局。判断「跑的是旧版本」时先看这一行。

### 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 命令存在但跑的是旧版 | `build/bin` 排在 `prefix/bin` 前 | 用 install 布局重新 source |
| `AUTONOMY_PATH` 指向错 | `AUTONOMY_INSTALL_PREFIX` 残留 | `unset` 后重新 source |
| 配置找不到 | `AUTONOMY_PATH` 与配置实际位置不符 | 显式设 `AUTONOMY_PATH` |
| PATH 越来越长 | 手工 export 而非 source 脚本 | 用脚本，它是幂等的 |
| `~/.autonomy` 不存在 | 从未 source 过 | source 一次即可创建 |
| ROS 相关库找不到 | 未开 `AUTONOMY_SETUP_ROS` | 设为 1 再 source |

容器解决「环境一致」：镜像里装好依赖，宿主机只提供源码与运行时参数。`docker/` 下有一套构建脚本
和一份 `docker/config/platforms.yaml`——后者是唯一的配置来源，平台决定用哪个镜像，profile 决定跑什么场景。

## 容器

### 什么时候用容器

同一套代码要在三种环境里跑：amd64 开发机、带 GPU 的 Isaac 仿真机、aarch64 板卡。差别集中在 base
镜像、GPU 直通与端口暴露上。把这些差异写进命令行参数会导致「换台机器就忘」，因此仓库把它们收进
`platforms.yaml` 的两个维度里。

| 场景 | 平台 | profile |
|---|---|---|
| 日常开发、CI | `x86_64` | 无（默认） |
| Isaac Sim 仿真 + WebRTC 串流 | `nvidia` | `webrtc` 或 `navrl` |
| 保留 Isaac 自带入口点 | `nvidia` | `isaac-kit` |
| 在 x86 镜像里交叉编 aarch64 | `nvidia` | `cross` |
| 板卡同架构原生调试 | `aarch64` | 无 |

### 三个平台、四个 profile

![平台与 profile](images/fig_docker_matrix.png)

`platforms.yaml` 里 `platforms` 与 `profiles` 是两张表，profile 只写与默认不同的项：

| 平台 | image | 附加项 |
|---|---|---|
| `x86_64` | `autonomy.platform.x86_64` | 无 |
| `nvidia` | `autonomy.platform.x86_64.nvidia` | `gpu: true`、`isaac: true` |
| `aarch64` | `autonomy.platform.aarch64` | `arch: arm64` |

| profile | 内容 |
|---|---|
| `webrtc` | 端口 `49100/udp` 与 `49100/tcp`；`LIVESTREAM=2`、`LIVESTREAM_PORT=49100`、`OMNI_KIT_ACCEPT_EULA=YES` |
| `navrl` | `use: webrtc`，容器名 `SpaceHero-navrl` |
| `isaac-kit` | `keep_entrypoint: true`，保留 Isaac 镜像自带入口点 |
| `cross` | 容器名 `SpaceHero-cross`；`CMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake`、`SYSROOT_DIR=/sysroot`、`AUTONOMY_CROSS=1` |

`navrl` 用 `use:` 继承 `webrtc` 的全部内容再改名，这是这份配置的复用机制——新增场景时优先用 `use`，
避免复制端口与环境变量。

### 构建镜像

两个架构各一个构建入口，参数不完全相同：

```bash
python3 docker/build_docker_x86_64.py          # tag: autonomy.platform.x86_64
python3 docker/build_docker_x86_64.py -n       # tag: autonomy.platform.x86_64.nvidia
python3 docker/build_docker_x86_64.py -c       # 不用缓存，从零重建
python3 docker/build_docker_aarch64.py -f docker/dockerfile/autonomy.aarch64.dockerfile
```

| 脚本 | 参数 | 说明 |
|---|---|---|
| `build_docker_x86_64.py` | `-c` / `-f` / `-n` | `-n` 切到 NVIDIA 变体并改 tag |
| `build_docker_aarch64.py` | `-c` / `-f`（**必填**） | 与 x86 脚本的参数差异只有这一处 |

标签由脚本写死，同名镜像会被覆盖。要保留多版本得在构建后自己 `docker tag`。改了依赖脚本后应加
`-c`，否则缓存会让镜像与脚本不一致。

### 运行容器

`docker/run_autonomy.py` 把「选平台 / 建容器 / 挂目录」三类参数收在一处：

```bash
python3 docker/run_autonomy.py --list-configs
python3 docker/run_autonomy.py --platform nvidia --profile webrtc
python3 docker/run_autonomy.py -p x86_64 -n yes --profile navrl
SYSROOT_DIR=<rootfs> python3 docker/run_autonomy.py --platform nvidia --profile cross --build
```

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--profile` | str，`default` | 场景：`webrtc` / `navrl` / `isaac-kit` / `cross` | 写错名字时找不到对应配置 |
| `--list-configs` | flag | 列出 `platforms.yaml` 里的平台与 profile 后退出 | 无副作用 |
| `-p/--platform` | str，按 profile 推断 | 覆盖平台（`x86_64` / `nvidia` / `aarch64` / `rockship`） | 与宿主架构不符时镜像无法运行 |
| `--build` | flag | 进容器后按预设编译一次 | 只构建镜像不等于编译产物 |
| `-n/--nvidia` | choices `auto`/`yes`/`no`，`auto` | 是否直通 GPU | 强制 `yes` 但没装驱动时启动失败 |
| `--force-recreate` | flag | 强制重建容器 | 会丢掉容器内的临时改动 |
| `--as-host-user` | flag | 以宿主 uid:gid 进入 | 构建步骤可能需要额外权限处理 |
| `--keep-isaac-entrypoint` | flag | 保留 Isaac 镜像入口点 | 只对 NVIDIA 衍生镜像有效 |
| `--data-volume` / `--datasets` | append / str，空 | 挂载数据卷与数据集 | 路径不存在时容器里是空目录 |
| `-P/--publish` | append，默认已含 8765/8766/5173 | 端口映射 | `--network=host` 时 docker 忽略它 |
| `--network` | str，默认 `host` | 网络模式 | 要端口映射必须改成 bridge |

三条最容易漏的语义：`--as-host-user` 不加时容器内是 root，编译产物与录制文件都归 root，回到宿主
无法直接编辑；`--nvidia` 要在构建与运行两处都开，只开一端等于没有 GPU；`--keep-isaac-entrypoint`
只对 NVIDIA 变体有意义，常规覆盖会破坏它准备渲染环境的入口点。

### 手写 docker run 时的两个参数

不用脚本、直接 `docker run` 时，有两个参数决定自研通道能否工作：

![docker run 的关键参数：私有 IPC、8 GB 共享内存、工作区挂载](images/fig_docker_flags.png)

```bash
docker run --rm -it \\
  --ipc=private --shm-size=8g \\
  -v "$PWD":/workspace/autonomy -w /workspace/autonomy \\
  autonomy.platform.x86_64 bash
```

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--ipc` | docker flag，取 `private` | 独立 IPC 命名空间 | 用 `shareable` 时与其它容器的信号量互相污染 |
| `--shm-size` | docker flag，取 `8g` | `/dev/shm` 上限 | 默认 64 MB，大包通道块分配失败 |
| `-v` | docker flag，宿主路径:容器路径 | 源码挂载 | 不挂载时编的是镜像里的旧代码 |

共享内存的定量说明：通道按块分配，容量上限约束「块大小 × 块数」之和。8 GB 来自基准与仿真的实测
需求；小于此值时表现为「小消息正常、点云失败」，而且错误信息不一定指向共享内存。进容器后可用
`df -h /dev/shm` 核对是否生效。

### 镜像与容器的分工

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[platforms.yaml] --> B[run_autonomy.py]
  B --> C[platform: image/arch/gpu]
  B --> D[profile: ports/env/entrypoint]
  C --> E[docker run]
  D --> E
  E --> F[容器内构建或运行]
  F --> G[--datasets / --data-volume]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,F,G process
  class A,C,D data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

### 容器启动参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--platform` | str，按 profile 推断 | 选镜像 | 架构不符时镜像拉不下来 |
| `--profile` | str，无 | 场景 | 缺 `webrtc` 时 49100 端口不暴露 |
| `--shm-size` | docker 参数（size），手写时默认 64 MB | 共享内存 | 大包通道失败 |
| `--ipc` | docker 参数（string），手写时共享 | IPC 命名空间 | 信号量串扰 |
| `--as-host-user` | flag，关 | 属主 | 产物归 root |

### 构建与运行

第一次用先看清单，确认平台与 profile 名：

```bash
python3 docker/run_autonomy.py --list-configs
```

带数据集与端口：

```bash
python3 docker/run_autonomy.py --platform x86_64 --as-host-user \\
  --datasets /data/datasets --publish 5005:5005
```

`--publish 5005:5005` 只是把端口映射出去；若容器内 `bridge.pb.txt` 的 `grpc.host` 仍是
`127.0.0.1`，容器外依然连不上，两处要一起改。

### 容器里的常见故障

| 现象 | 原因 | 处理 |
|---|---|---|
| 点云通道失败、小消息正常 | `/dev/shm` 太小 | 加 `--shm-size=8g` 与 `--ipc=private` |
| GPU 不可用 | 只在构建或只在运行时开了 nvidia | 两处都开 |
| Isaac 起不来 | 入口点被覆盖 | 用 `isaac-kit` profile 或 `--keep-isaac-entrypoint` |
| 产物归 root | 未加 `--as-host-user` | 加上并重建容器 |
| 编译的是旧代码 | 忘了 `-v` 挂载 | 检查挂载路径与工作目录 |
| 镜像与脚本不一致 | 改脚本后复用缓存 | 加 `-c` 重建 |
| 49100 端口连不上 | 未选 `webrtc` profile | 换 profile 或手工 `--publish` |
| aarch64 脚本报缺参数 | `-f` 是必填 | 显式给 Dockerfile 路径 |
