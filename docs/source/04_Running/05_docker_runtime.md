# 容器运行时

镜像构建在[安装章节](../02_Installation/05_docker.md)，本页只讲运行：挂载、共享内存、端口与路径。
四件事任一不对，容器里的程序都表现为「能起来但没数据」。

## 问题与适用场景

容器把「依赖」与「代码」分开，代价是四个边界要自己划：文件从哪来（挂载）、内核资源给多少
（`/dev/shm`、IPC）、外面能不能连进来（端口）、以及相对路径相对谁（工作目录）。这四条都不是
Docker 默认值能满足的，且错了之后报错点往往离原因很远。

| 场景 | 用脚本还是手写 | 理由 |
|---|---|---|
| 日常开发 | `docker/run_autonomy.py` | 平台与 profile 已固化，`/dev/shm` 与 IPC 默认对 |
| 一次性排查 | 手写 `docker run` | 参数可控，便于逐项验证 |
| CI | 脚本 + `--as-host-user` | 产物属主可控 |
| 多容器共存 | 必须 `--ipc=private` | 否则信号量串扰 |

## 两种起法

推荐用脚本，它把平台、profile 与容器参数一起处理：

```bash
python3 docker/run_autonomy.py --platform x86_64 --as-host-user
python3 docker/run_autonomy.py --platform nvidia --profile webrtc
python3 docker/run_autonomy.py --platform x86_64 --datasets /data/datasets --publish 5005:5005
```

等价的裸命令，用于逐项验证参数：

```bash
docker run --rm -it \\
  --ipc=private --shm-size=8g \\
  -v "$PWD":/workspace/autonomy \\
  -w /workspace/autonomy \\
  <image> bash
```

![容器的四条边界与对应参数，越界时的症状写在右侧](images/fig_runtime_bounds.png)

## 四个参数与后果

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--ipc` | docker flag，取 `private` | 独立 IPC 命名空间 | 误用 `shareable` 时与其他容器的信号量互相污染 |
| `--shm-size` | docker flag，取 `8g` | `/dev/shm` 上限 | 小于 8 GB 时大包通道块分配失败 |
| `-v` | docker flag，宿主路径:容器路径 | 容器看到宿主源码 | 不挂载时编译的是镜像内旧代码 |
| `-w` | docker flag，路径 | 工作目录，决定相对路径如何解析 | 设错时找不到 `conf` 与 `data` |

共享内存是自研通道的硬约束：容量上限约束「块大小 × 块数」之和。小于 8 GB 时，10 MiB 量级的
点云会失败，而报错不一定指向共享内存——所以进容器第一件事应当是核对容量：

```bash
df -h /dev/shm | tail -1     # 应等于 --shm-size
```

## 容器内启动

与宿主一致，只把路径换成容器内路径：

```bash
export PATH="/workspace/autonomy/build/release/bin:$PATH"
export AUTOLINK_LAUNCH_PATH="/workspace/autonomy/autonomy/system/launch"
cd /workspace/autonomy && mkdir -p data/maps
autolink launch start autonomy.launch
```

三处容易漏：`build/release/bin` 而不是 `build/bin`（用预设构建时产物在预设目录下）；
`AUTOLINK_LAUNCH_PATH` 必须指向容器内路径；`data/maps` 要给定位写状态文件用。

## 路径对照

容器内外的同一文件有两个路径，混用是「改了没生效」的常见原因：

| 用途 | 宿主路径 | 容器内路径 |
|---|---|---|
| 源码 | `$PWD` | `/workspace/autonomy` |
| 构建产物 | `$PWD/build/release` | `/workspace/autonomy/build/release` |
| 配置 | `$PWD/autonomy/<域>/conf` | `/workspace/autonomy/autonomy/<域>/conf` |
| 地图 | `$PWD/data/maps` | `/workspace/autonomy/data/maps` |
| 数据集 | `--datasets` 指定 | 由脚本决定挂载点 |

容器里改源码不需要重建镜像（挂载生效），但**改了依赖或 CMake 配置要重建镜像**——它们不在挂载
范围内。

## 端口与监听地址

`--publish 5005:5005` 只解决「容器外能连到容器内 5005」。若容器内 `bridge.pb.txt` 的 `grpc.host`
仍是 `127.0.0.1`，映射出去依然连不上，因为服务端只监听回环。两处要一起改：

$$
\text{可达}=\text{端口映射}\ \wedge\ \text{监听地址}\ne\text{回环}
$$

```bash
grpcurl -plaintext localhost:5005 list
```

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[宿主源码 $PWD] -->|-v| B["/workspace/autonomy"]
  B --> C[容器内构建 build/release]
  C --> D[autolink launch start autonomy.launch]
  D --> E[bridge 监听 5005]
  E -->|--publish| F[宿主 5005]
  G[--datasets] --> B

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,E,F,G process
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--shm-size` | docker 参数（size），64 MB（Docker 默认） | 共享内存 | 大包通道失败 |
| `--ipc` | docker 参数（string），`shareable` | IPC 命名空间 | 多容器串扰 |
| `-w` | docker 参数（path），`/` | 工作目录 | 相对路径找不到配置 |
| `--publish` | docker 参数（可重复），无 | 端口映射 | 平台连不上 |
| `--as-host-user` | flag，关 | 以宿主 UID 运行 | 产物归 root |

## 使用指南

进容器后按四步自检，与[运行验证](07_verification.md)的四层验证对应：

```bash
df -h /dev/shm | tail -1                                   # 1 共享内存
ls build/release/bin | head                                 # 2 产物在预设目录
echo $AUTOLINK_LAUNCH_PATH                                  # 3 launch 路径
autolink node list                                          # 4 进程是否都在
```

四项都过再启动全栈。第 1、2 项错了，后面所有排错都会走弯路。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 点云通道失败、小消息正常 | `/dev/shm` 不足 | `--shm-size=8g --ipc=private` |
| `autolink launch` 找不到文件 | 容器内路径写成宿主路径 | 用 `/workspace/autonomy/...` |
| `autolink.*` 命令不存在 | PATH 未含 `build/release/bin` | 显式 export，或用脚本挂载的来源 |
| 配置改了不生效 | 改的是宿主另一份拷贝 | 对照路径表确认是同一个文件 |
| 平台连不上 5005 | 只做了端口映射 | 同时改 `grpc.host` |
| 产物归 root | 未加 `--as-host-user` | 加上并重建容器 |
| 定位不写地图 | 容器内缺 `data/maps` | `mkdir -p data/maps` |

## 小结

运行容器要管四件事：挂载（代码从哪来）、共享内存（`--shm-size=8g` 加 `--ipc=private`）、端口
（映射与监听地址一起改）、工作目录与路径（容器内是 `/workspace/autonomy`）。用
`run_autonomy.py` 可省掉前三项的配置；手写 `docker run` 时必须逐项给全。

## 延伸阅读

- 镜像构建与平台/profile：[Docker 安装](../02_Installation/05_docker.md)
- 环境变量与布局：[环境变量](04_environment.md)
- 多进程启动文件：[多进程栈](03_autonomy_process.md)
- 通道与共享内存：[通道](../03_Communication/03_channel.md)

接下来读：[ROS 2 集成](06_ros2_integration.md)。
