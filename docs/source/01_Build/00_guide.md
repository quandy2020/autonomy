# 安装构建指南

编译只在 Docker 容器 `SpaceHero` 里进行。工作区是 colcon 布局：`autonomy/src/autonomy`。镜像从仓库拉取，宿主机不装依赖、不跑 `colcon`。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 第一次装，按步骤编出可用二进制 | [快速安装](01_quickstart.md) |
| 改 CMake 开关、交叉编译、批量上板、按报错定位 | [编译与部署](02_build_deploy.md) |

## 工作区布局

| 宿主机目录 | 作用 |
|---|---|
| `autonomy/` | colcon 工作区根，也是 `AUTONOMY_ENV` |
| `autonomy/src/autonomy/` | 本仓库 |
| `autonomy/build/autonomy/` | colcon 产物 |
| `autonomy/install/` | colcon 安装树 |

容器内路径就是把开头的 `autonomy/` 换成 `/workspace/autonomy`。`run_autonomy.py` 按 `AUTONOMY_ENV` 做这个挂载，所以变量必须指向 `autonomy/`，不能指向 `src/autonomy`。

## 四步验收

四步都在同一条路径上，每步都有能直接看的产物。产物目录是工作区的 `build/autonomy`，不是仓库里的 `src/autonomy/build`。

| 阶段 | 在哪做 | 验收 |
|---|---|---|
| 克隆 | 宿主机 | `src/autonomy/CMakeLists.txt` 存在 |
| 拉镜像 | 宿主机 | 本地有 `autonomy.platform.x86_64.nvidia:latest` |
| 起容器 | 宿主机 | `docker ps` 能看到 `SpaceHero` |
| 编译 | 容器内 | `build/autonomy/bin/autolink` 存在 |

## 装不上先看

| 常见失败 | 原因 | 处理 |
|---|---|---|
| 容器里看不到源码 | 没设 `AUTONOMY_ENV`，或指到了 `src/autonomy` | 在 `autonomy/` 执行 `export AUTONOMY_ENV="$PWD"` |
| 启动脚本开始本地构建镜像 | 镜像没打成本地标签 | `docker tag` 成不带 `quandy/` 的名字 |
| 宿主机找不到编译器或依赖 | 在宿主机上跑了 `colcon build` | 进入 `SpaceHero` 再编译 |
| 找不到 `autolink` | 编完没 source，或没设 `AUTONOMY_BUILD_DIR` | 设到工作区 `build` 后重新 source |
| 点云通道一跑就失败 | 容器 `/dev/shm` 只有 64 MB | 手写 `docker run` 时加 `--shm-size=8g --ipc=private` |
| 编译成功但命令还是旧版 | 镜像里装了旧二进制，`PATH` 先命中它 | 用 colcon 布局重新 source 环境脚本 |

## 阅读顺序

先[快速安装](01_quickstart.md)，编出二进制；再[编译与部署](02_build_deploy.md)看参数、交叉与上板；之后进[运行部署指南](../02_Run/00_guide.md)。
