# 快速安装

编译只在容器 `SpaceHero` 里进行。宿主机只准备三样东西：colcon 工作区、本地镜像、指向工作区根的 `AUTONOMY_ENV`。交叉编译、CMake 开关和批量部署见[编译与部署](02_build_deploy.md)。

![六步安装与每步的产物](images/fig_install_steps.svg)

*看六步是否落在同一条路径上。产物目录是工作区的 `build/autonomy`，不是仓库内的 `src/autonomy/build`。*

:::{warning}
**`AUTONOMY_ENV` 必须指向工作区根 `autonomy/`。**
指向 `src/autonomy` 时，容器会把仓库当成工作区，colcon 找不到包。
:::

## 问题与适用场景

依赖装在镜像里，源码挂进容器，产物写回宿主机工作区。三件事各自独立，缺一件后面的命令都会对不上。

| 要解决的问题 | 做法 | 做错的后果 |
|---|---|---|
| 工具链放哪 | 用镜像，宿主机不装依赖、不跑 `colcon` | 宿主机编译会缺库 |
| 源码放哪 | 仓库克隆到 `autonomy/src/autonomy` | 不在 `src/` 下时 colcon 找不到包 |
| 容器看见哪 | `AUTONOMY_ENV` 指向 `autonomy/`，挂到 `/workspace/autonomy` | 指到 `src/autonomy` 时工作区布局错 |
| 用哪张镜像 | 本地标签 `autonomy.platform.x86_64.nvidia` | 只保留 `quandy/` 前缀时脚本会本地构建 |
| 怎么选平台 | `-p x86_64 -n yes` 合成平台 `nvidia` | `-n no` 会进无 GPU 的 x86 镜像 |

| 宿主机路径 | 容器内路径 | 作用 |
|---|---|---|
| `autonomy/` | `/workspace/autonomy` | colcon 工作区根，也是 `AUTONOMY_ENV` |
| `autonomy/src/autonomy/` | `/workspace/autonomy/src/autonomy` | 本仓库 |
| `autonomy/build/autonomy/` | `/workspace/autonomy/build/autonomy` | colcon 产物 |

## 使用指南

按下面四步做。前三步在宿主机，最后一步在容器里。每一步都在上一步的产物上加一件事。

### 克隆工作区

**宿主机，任意空目录。**

```bash
mkdir -p autonomy/src && cd autonomy/src
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd ..
export AUTONOMY_ENV="$PWD"
echo "$AUTONOMY_ENV"
ls src/autonomy/CMakeLists.txt
```

`echo` 应打印工作区根路径。`ls` 能列出文件，说明仓库落在 `src/autonomy`。子模块漏了时，容器里编译会在链接期失败。

### 拉取镜像

**宿主机。** 启动脚本认的是不带 `quandy/` 的本地标签。先拉再打标签。

```bash
docker pull quandy/autonomy.platform.x86_64.nvidia:latest
docker tag quandy/autonomy.platform.x86_64.nvidia:latest \
  autonomy.platform.x86_64.nvidia:latest
docker image ls | grep autonomy.platform.x86_64.nvidia
```

输出里应出现 `autonomy.platform.x86_64.nvidia`。没有这一行时，启动脚本会开始本地构建镜像。

### 启动容器

**宿主机，工作区根目录。** 先用最小命令起容器。

```bash
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes
```

这条命令会占用当前终端。`-p x86_64` 选 x86，`-n yes` 强制 NVIDIA 镜像，合在一起平台是 `nvidia`。容器名默认 `SpaceHero`，默认以 root 进入，网络模式默认 `host`。

**宿主机，另开一个终端。**

```bash
docker exec -it SpaceHero bash
cd /workspace/autonomy
pwd
ls src/autonomy/docker/run_autonomy.py
```

`pwd` 应打印 `/workspace/autonomy`。`ls` 能看到启动脚本，说明工作区挂载正确。

:::{tip}
**先看清单，再改开关。**
`python3 src/autonomy/docker/run_autonomy.py --help` 打印全部开关。
`--list-configs` 列出 `platforms.yaml` 里的平台与 profile 后退出。
:::

最小命令跑通后，再按场景加开关：

| 要做的事 | 在最小命令上加什么 |
|---|---|
| 新文件归当前用户 | `--as-host-user` |
| 不用 GPU | 把 `-n yes` 改成 `-n no` |
| 换场景 | `--profile webrtc` |
| 把额外参数交给 `docker run` | `-- --ipc=private --shm-size=8g` |
| 板端交叉编译 | 这条路径不加 `--build`，见[编译与部署](02_build_deploy.md) |

```bash
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes --as-host-user
```

```bash
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n no
```

```bash
python3 src/autonomy/docker/run_autonomy.py --platform nvidia --profile webrtc
```

```bash
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes -- --ipc=private --shm-size=8g
```

`--` 后面的参数原样交给 `docker run`。`--build` 会在容器里跑 `cmake --preset jdr-board`，桌面全量编译不加这个开关。

### 编译并注入环境

**容器内，工作区根目录 `/workspace/autonomy`。** 先编译，再把工作区的 `build` 指给环境脚本。

```bash
colcon build --packages-up-to autonomy
export AUTONOMY_BUILD_DIR="$PWD/build"
source src/autonomy/scripts/setup_environment.bash
which autolink
ls build/autonomy/bin/autolink
```

| 检查 | 预期 |
|---|---|
| colcon 日志末尾 | 出现完成摘要，且没有 `Failed` |
| `which autolink` | `/workspace/autonomy/build/autonomy/bin/autolink` |
| `ls build/autonomy/bin/autolink` | 文件存在 |

`setup_environment.bash` 默认把 `AUTONOMY_ROOT` 设成仓库目录。必须显式设置 `AUTONOMY_BUILD_DIR`，source 才会把 colcon 产物放进 `PATH`。

编完后启动见[快速运行](../02_Run/02_quickstart.md)。启动入口是 `autolink launch start autonomy.launch`。

## 参数

CLI 覆盖同名环境变量。未给 `-p/--platform` 时，脚本按本机架构和已有镜像推断。`-p nvidia` 等价于 x86 加 NVIDIA 镜像。`-p x86_64 -n auto` 时，优先用本地已有的 NVIDIA 镜像。

### 启动开关

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-p/--platform` | str，未给则按本机架构和已有镜像推断 | 选平台：`x86_64` / `nvidia` / `aarch64` / `rockship` | 架构不符时镜像无法运行 |
| `-n/--nvidia` | choices `auto`/`yes`/`no`，默认 `auto` | 是否用 NVIDIA 镜像 | `yes` 但本地没有该镜像时会开始构建 |
| `--profile` | str，默认 `default` | 场景：`webrtc` / `navrl` / `isaac-kit` / `cross` | 名字写错时找不到配置 |
| `--list-configs` | flag，默认关 | 列出平台与 profile 后退出 | 无副作用 |
| `--build` | flag，默认关 | 一次性交叉编译 `jdr-board`；单独使用时平台默认 `rockship` | 日常 colcon 编译会被它打断 |
| `--force-recreate` | flag，默认关 | 删掉同名容器后重建 | 容器内未挂载的改动会丢 |
| `--as-host-user` | flag，默认关 | 以宿主 uid:gid 进入，默认是 root | 不加时新文件归 root |
| `--keep-isaac-entrypoint` | flag，默认关 | 保留 Isaac 镜像自带入口点 | 可能自动拉起 Kit 或流式服务 |
| `--data-volume` | 可重复，默认空 | 挂载数据卷，格式 `HOST[:CONTAINER[:MODE]]` | 路径不存在时容器里是空目录 |
| `--datasets` | str，默认空 | 数据集根目录，默认挂到 `/data` 且只读 | 路径错时容器读不到数据 |
| `-P/--publish` | 可重复，默认已含 8765/8766/5173 | 端口映射 `HOST:CONTAINER` | `--network=host` 时 Docker 忽略它 |
| `--network` | str，默认 `host` | Docker 网络模式 | 要端口映射必须改成 `bridge` |

### 环境变量

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `AUTONOMY_ENV` | 路径，未设置则向上查找工作区 | 挂到 `/workspace/autonomy` 的宿主机目录 | 指错时容器里看不到源码 |
| `AUTONOMY_CONTAINER_NAME` | str，默认 `SpaceHero` | 容器名 | 改名后 `docker exec SpaceHero` 会失败 |
| `AUTONOMY_NETWORK` | str，默认 `host` | `--network` 的环境变量形式 | 与 CLI 不一致时以 CLI 为准 |
| `AUTONOMY_PORTS` | str，未设置或为空时用 YAML/默认三端口 | `-P/--publish` 的环境变量形式 | 写错端口时映射到错误服务 |
| `AUTONOMY_RUN_AS_HOST_USER` | `1`/`true`/`yes`，默认关 | `--as-host-user` 的环境变量形式 | 打开后 colcon 可能遇到权限问题 |
| `AUTONOMY_FORCE_RECREATE` | `1`/`true`/`yes`，默认关 | `--force-recreate` 的环境变量形式 | 会丢掉容器内临时改动 |
| `AUTONOMY_KEEP_ISAAC_ENTRYPOINT` | `1`，默认关 | `--keep-isaac-entrypoint` 的环境变量形式 | 只对 NVIDIA 镜像有效 |
| `AUTONOMY_DATA_VOLUMES` | str，默认空 | `--data-volume` 的环境变量形式 | CLI 一旦给出就覆盖它 |
| `AUTONOMY_DATASETS` | 路径，默认空 | `--datasets` 的环境变量形式 | CLI 一旦给出就覆盖它 |

下一步：[编译与部署](02_build_deploy.md)。
