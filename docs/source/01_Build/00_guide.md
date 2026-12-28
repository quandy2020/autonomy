# 安装构建指南

编译只在 Docker 容器 `SpaceHero` 里进行。工作区是 colcon 布局：`autonomy/src/autonomy`。镜像从仓库拉取，宿主机不装依赖、不跑 `colcon`。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 按步骤编出可用二进制 | [快速安装](01_quickstart.md) |
| 看容器、colcon 与环境注入 | [编译与部署](02_build_deploy.md) |
| 交叉编译或批量发多台 | [编译与部署](02_build_deploy.md) |
| 按报错定位 | [编译与部署](02_build_deploy.md) |

| 常见失败 | 原因 | 处理 |
|---|---|---|
| 容器里看不到源码 | 没设 `AUTONOMY_ENV`，或指到了 `src/autonomy` | 在 `autonomy/` 执行 `export AUTONOMY_ENV="$PWD"` |
| 启动脚本开始本地构建镜像 | 镜像没打成本地标签 | `docker tag` 成不带 `quandy/` 的名字 |
| 宿主机找不到编译器或依赖 | 在宿主机上跑了 `colcon build` | 进入 `SpaceHero` 再编译 |
| 找不到 `autolink` | 编完没 source，或没设 `AUTONOMY_BUILD_DIR` | 设到工作区 `build` 后重新 source |

## 工作区布局

| 宿主机路径 | 容器内路径 | 作用 |
|---|---|---|
| `autonomy/` | `/workspace/autonomy` | colcon 工作区根，也是 `AUTONOMY_ENV` |
| `autonomy/src/autonomy/` | `/workspace/autonomy/src/autonomy` | 本仓库 |
| `autonomy/build/autonomy/` | `/workspace/autonomy/build/autonomy` | colcon 产物 |
| `autonomy/install/` | `/workspace/autonomy/install` | colcon 安装树 |

`run_autonomy.py` 按 `AUTONOMY_ENV` 把工作区挂到 `/workspace/autonomy`。这个变量必须指向 `autonomy/`，不能指向 `src/autonomy`。

## 四个阶段

| 阶段 | 在哪做 | 验收 |
|---|---|---|
| 克隆 | 宿主机 | `src/autonomy/CMakeLists.txt` 存在 |
| 拉镜像 | 宿主机 | 本地有 `autonomy.platform.x86_64.nvidia:latest` |
| 起容器 | 宿主机 | `docker ps` 能看到 `SpaceHero` |
| 编译 | 容器内 | `build/autonomy/bin/autolink` 存在 |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["快速安装"] --> B["编译与部署"]
  B --> C["运行部署指南"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B process
  class C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次装先走[快速安装](01_quickstart.md)。要看参数、交叉编译或上板，再读[编译与部署](02_build_deploy.md)。

下一章：[运行部署指南](../02_Run/00_guide.md)。
