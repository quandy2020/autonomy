# Autoviz 部署

参照 [QGroundControl `deploy/`](https://github.com/mavlink/qgroundcontrol/tree/master/deploy) 布局，提供 Autoviz 专用打包与开发容器脚本。Autoviz 为**独立 CMake 工程**（`cmake -S autoviz -B build`），仅依赖同级的 `autolink` / `automsgs`，不构建 `libautonomy`。

## 目录

| 路径 | 用途 |
|------|------|
| [`linux/`](linux/) | Ubuntu：依赖安装、构建、AppDir / `.deb` |
| [`macos/`](macos/) | macOS：Homebrew 构建、`Autoviz.app` / DMG 打包脚本 |
| [`windows/`](windows/) | Windows 安装说明（见 [部署与快速开始](../../docs/source/08_autoviz/02_quickstart.md)） |

完整运行时依赖、环境变量与安装布局见 [部署与快速开始](../../docs/source/08_autoviz/02_quickstart.md)。

## 容器内构建

在已有 Autonomy 开发镜像（如 SpaceHero，镜像由仓库根 `docker/` 构建）中挂载源码，等价于在容器里跑
`tools/configure.py` 与 `tools/build.py`：

```bash
docker run --rm -it \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  -v /path/to/src/autonomy:/project/source \
  -w /project/source/autoviz \
  spacehero \
  bash -lc 'python3 tools/configure.py --release && python3 tools/build.py'
```

产物：`autoviz/build/bin/autoviz`。GUI 运行需挂载 X11/Wayland 与 GPU（`-e DISPLAY -v /tmp/.X11-unix` 等），
见 [部署与快速开始](../../docs/source/08_autoviz/02_quickstart.md)。

## Linux / Ubuntu

推荐 **Ubuntu 24.04**（系统 Qt 6.4，含 `OpenGLWidgets`）。步骤见 [`linux/README.md`](linux/README.md)。

```bash
./deploy/linux/install_deps.sh
./deploy/linux/build.sh --release --deb
sudo apt install ./dist/linux/autoviz_*.deb
```

Monorepo（已有 `build/autonomy`）只打包：

```bash
cd src/autonomy/autoviz
./deploy/linux/create_deb.sh --build-dir ../../../../build/autonomy
# 或: AUTONOMY_BUILD_DIR=/path/to/build/autonomy ./deploy/linux/create_deb.sh
```

详见 [`linux/README.md`](linux/README.md)。

## 与主仓库 Docker 的关系

- **仓库根 `docker/`**：完整 Autonomy 栈（Ceres、OpenCV、gRPC 等 thirdparty 安装），SpaceHero 等开发环境。
- **本机部署**用 [`linux/`](linux/) 的 Ubuntu 24.04 流程；容器基础镜像的 Qt 版本可能低于 6.4，缺 `OpenGLWidgets` 时 configure 会失败。
