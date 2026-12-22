# 容器问题

容器里的问题集中在三处接缝：路径、IPC、库版本。先说清一个前提——`docker/run_autonomy.py`
缺省用 `--net=host` 与 `--privileged`，并显式挂了七条路径；**没有**传 `--ipc`。

![七条挂载与三处接缝](images/fig_docker_layers.png)

左表是脚本实际拼进 `docker run` 的挂载：`-v <repo>:/workspace/autonomy`、`-v /dev:/dev`、
`-v /run/dbus:/run/dbus`、`-v /etc/localtime:/etc/localtime:ro`、
`-v /lib/modules:/lib/modules:ro`、X11 套接字、以及 `--datasets` 给的只读 `/data`。右侧三条
对应三类症状——找到、传不动、跑崩。

## 路径

| 现象 | 原因 | 处理 |
|---|---|---|
| 看不到源码改动 | 挂载点不是仓库根 | 确认 `autonomy_dev_dir` 指向该 checkout |
| 报某个路径不存在 | 用了宿主绝对路径 | 换成 `/workspace/autonomy/...` |
| 写文件失败 | 挂载为 `:ro` | `/data` 与 `/lib/modules` 是只读的 |

第三条不只是权限：`--datasets` 挂进来的 `/data` 本来就是只读，往里写会失败，这不是 bug。

路径的判断方法很简单——先问「这条命令现在跑在宿主还是容器里」。容器内的工作目录固定是
`/workspace/autonomy`，脚本里的 `-v` 也只映射这一个仓库根。

## IPC 与共享内存

这是最容易误判的一处。`run_autonomy.py` 没有传 `--ipc`，所以容器拿到的是**私有 IPC 命名空间**
与 Docker 缺省的 64 MB `/dev/shm`：

| 现象 | 原因 |
|---|---|
| 同容器内多进程正常，跨容器收不到 | 两个容器 IPC 命名空间不同 |
| 小消息正常、点云/图像收发失败 | `/dev/shm` 超 64 MB |
| 报 `Bus error` 或段错误 | 共享内存段分配失败 |

三条都是「传输层看起来正常，大数据量时突然不行」。同容器内跨进程不受影响，因为共享的是同一个
`/dev/shm`。

脚本不暴露 IPC 开关，需要共享内存时手动起一个容器，镜像名取自 `config/platforms.yaml`：

```bash
docker run -it --name SpaceHero-shm \
  --ipc=host --shm-size=8g \
  --net=host --privileged \
  -v "$PWD":/workspace/autonomy -v /dev:/dev \
  -v /etc/localtime:/etc/localtime:ro -v /run/dbus:/run/dbus \
  -v /lib/modules:/lib/modules:ro \
  --workdir /workspace/autonomy \
  autonomy.platform.x86_64 bash
```

两个容器共享内存时，`--ipc` 要指向同一个容器（`--ipc=container:<name>`）或都用 `host`。要让两个容器共享内存，必须让它们的 `--ipc` 指向同一个命名空间（或都用 `host`），
并按数据量提高 shm 上限；只改 `--ipc` 不改大小，仍会在大包上失败。

## 库与版本

| 现象 | 原因 | 处理 |
|---|---|---|
| 缺库 | 运行期依赖未带入 | 补齐依赖 |
| 启动即崩 | 库版本不一致 | 统一版本 |
| 命令找不到 | 环境未加载 | 容器内重新 source |

第二条在「宿主构建、容器运行」模式下最常见：宿主上的 glog / protobuf / ceres 与镜像里的不是同一份，
链接期通过、运行期崩。判断方法是比对两侧的 `ldd` 输出，而不是猜。

## 网络与端口

| 事实 | 后果 |
|---|---|
| 缺省 `--net=host` | 服务直接占用宿主端口 |
| host 模式下 `-P/--publish` 被 Docker 忽略 | 映射不生效，别指望改端口 |
| 缺省已含 8765 / 8766 / 5173 | Foxglove、OrbisView、Vite 可直接访问 |
| 需要端口映射时改用 `--network bridge` | 非 host 模式才能 `-p` |

「`-p` 我写了但没生效」几乎总是因为在 host 模式下——不是 Docker 有问题。

## 用户与属主

| 方式 | 行为 |
|---|---|
| 缺省 | 以 root 进入容器 |
| `--as-host-user` | 以宿主 `uid:gid` 进入 |
| 环境变量 | `AUTONOMY_RUN_AS_HOST_USER=1`，等价于上一条 |

用 `--as-host-user` 后，容器内新建的文件在宿主上属主是你自己；代价是 `install_*.sh` 与部分构建
步骤可能需要额外权限处理。二进制产物属主混乱通常就出在这一项。

## 常用参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-p/--platform` | str，按 profile 推断 | 选平台：`nvidia` / `x86_64` / `aarch64` / `rockship` | 与宿主架构不符时镜像无法运行 |
| `-n/--nvidia` | choices `auto`/`yes`/`no`，`auto` | 选是否直通 GPU | 强制 `yes` 但没驱动时启动失败 |
| `--build` | flag | 进容器后跑 `cmake --preset jdr-board` 并编译 | 只构建镜像不等于编译产物 |
| `--force-recreate` | flag | 强制重建容器（cgroup 卡住时退到 `-2` 后缀） | 容器内临时改动丢失 |
| `--datasets` | str，空 | 只读挂载到 `/data` | 路径不存在时容器里是空目录 |
| `--data-volume` | append，空 | 额外数据卷，可重复 | 同上 |
| `--list-configs` | flag | 列出 `config/platforms.yaml` 里的平台与 profile | 无副作用 |

`--build` 是 `docker run --rm` 一次性执行，不是进容器里敲命令。

## 失效条件

| 条件 | 现象 |
|---|---|
| 两个容器各用私有 IPC | 跨容器共享内存静默失败 |
| `/dev/shm` 保持缺省 64 MB | 大点云传输失败，小消息正常 |
| host 网络下写 `-p` | 映射被忽略，服务仍占原端口 |
| 宿主与镜像库版本不同 | 启动即崩，日志里只有信号 |

## 小结

容器问题按「路径 → IPC → 库」三段查。路径看 `/workspace/autonomy`，IPC 看有没有对齐 `--ipc`
与 shm 上限，库看两侧版本是否一致。`--net=host` 下 `-p` 无效是一条常见误判。

## 延伸阅读

- 容器内跑起来：[容器运行时](../04_Running/05_docker_runtime.md)
- 依赖安装：[安装问题](02_installation.md)
- 通信排查：[通信问题](06_autolink.md)
