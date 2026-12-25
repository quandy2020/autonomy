# Docker 安装

容器解决「环境一致」：镜像里装好依赖，宿主机只提供源码与运行时参数。`docker/` 下有一套构建脚本
和一份 `docker/config/platforms.yaml`——后者是唯一的配置来源，平台决定用哪个镜像，profile 决定跑什么场景。

## 问题与适用场景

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

## 三个平台、四个 profile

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

## 构建镜像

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

## 运行容器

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
| `--build` | flag | 进容器后跑 `cmake --preset jdr-board` 并编译 | 只构建镜像不等于编译产物 |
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

## 手写 docker run 时的两个参数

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

## 数据流与接口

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

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--platform` | str，按 profile 推断 | 选镜像 | 架构不符时镜像拉不下来 |
| `--profile` | str，无 | 场景 | 缺 `webrtc` 时 49100 端口不暴露 |
| `--shm-size` | docker 参数（size），手写时默认 64 MB | 共享内存 | 大包通道失败 |
| `--ipc` | docker 参数（string），手写时共享 | IPC 命名空间 | 信号量串扰 |
| `--as-host-user` | flag，关 | 属主 | 产物归 root |

## 使用指南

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

## 失败模式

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

## 小结

`platforms.yaml` 把差异收成两维：平台选镜像与架构，profile 选端口、环境变量与入口点行为。手写
`docker run` 时 `--ipc=private` 与 `--shm-size=8g` 必须同时给。`--as-host-user`、`--nvidia` 两处
都开、`-f` 必填是三个最容易漏的细节。

## 延伸阅读

- 依赖清单与冲突处理：[依赖安装](04_dependencies.md)
- 共享内存与通道：[通道](../03_Communication/03_channel.md)
- 容器内配环境：[环境配置](07_environment.md)
- 板端交叉发布：[嵌入式板端](09_embedded_board.md)

接下来读：[编译与模块化](06_build.md)。
