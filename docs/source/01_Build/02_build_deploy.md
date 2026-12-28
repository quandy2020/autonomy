# 编译与部署

编译只在 `SpaceHero` 里进行。工作区根执行 `colcon build --packages-up-to autonomy`。板端仍用 nvidia 镜像的 `cross` profile。编完之后在同一个容器里 source。

## 容器内全量编译

![容器内全量编译：colcon，板端 cross](images/fig_build_presets.svg)

*看两条路径的构建目录。日常开发走 `build/autonomy`，板端交叉走 `build/jdr-board`。*

| 路径 | 镜像 | 构建目录 | 关键差异 |
|---|---|---|---|
| colcon | `autonomy.platform.x86_64.nvidia` | `build/autonomy` | `--packages-up-to autonomy` |
| `jdr-board` | `autonomy.platform.x86_64.nvidia` | `build/jdr-board` | 交叉工具链，关测试与 GUI |

日常开发走 colcon。

**宿主机，工作区根目录。**

```bash
docker pull quandy/autonomy.platform.x86_64.nvidia:latest
docker tag quandy/autonomy.platform.x86_64.nvidia:latest \
  autonomy.platform.x86_64.nvidia:latest
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes
```

**宿主机，另开一个终端。**

```bash
docker exec -it SpaceHero bash
cd /workspace/autonomy
```

**容器内，工作区根目录。**

```bash
colcon build --packages-up-to autonomy
export AUTONOMY_BUILD_DIR="$PWD/build"
source src/autonomy/scripts/setup_environment.bash
which autonomy.planning
```

colcon 日志应出现完成摘要，且没有 `Failed`。`which` 应指向 `/workspace/autonomy/build/autonomy/bin/autonomy.planning`。单独的 `--build` 不会走 colcon，它默认编板端预设。

## 两层开关

| 层 | 前缀 | 例子 |
|---|---|---|
| 业务域 | `AUTONOMY_BUILD_<MOD>` | `AUTONOMY_BUILD_PLANNING` |
| 产品与能力 | `BUILD_*` | `BUILD_GRPC`、`BUILD_AUTOVIZ` |

colcon 默认把业务域全开。在容器里写 `-DBUILD_PLANNING=OFF` 不会关掉规划域。CMake 会提示 `Manually-specified variables were not used`，构建仍照常进行。确认某个域是否编进去，看容器里构建目录中 `CMakeCache.txt` 的 `Selected projects`。

## 环境脚本

| 场景 | 用哪个脚本 |
|---|---|
| 在 colcon 工作区里开发 | `source src/autonomy/scripts/setup_environment.bash` |
| 安装后使用 | `source <prefix>/share/autonomy/setup.bash` |
| CI | 加 `AUTONOMY_SETUP_QUIET=1` |

| 布局 | `AUTONOMY_ROOT` | `AUTONOMY_PATH` |
|---|---|---|
| install | `AUTONOMY_INSTALL_PREFIX` | 同值 |
| source | 仓库根，即 `src/autonomy` | 同值 |

两种布局下，`AUTONOMY_BUILD_DIR` 默认是 `<ROOT>/build`。colcon 工作区要把这个变量指到工作区的 `build`，否则 `PATH` 里没有 `build/autonomy/bin`。

产物在挂载出来的 `build/autonomy`。容器里的 `which` 指向 `build/autonomy/bin` 是 colcon 布局。指向 `/usr/local/bin` 说明用的是镜像里的旧安装。

## 容器

`docker/config/platforms.yaml` 是唯一配置来源：平台决定镜像，profile 决定场景。

| 平台 | 镜像 | 要点 |
|---|---|---|
| `x86_64` | `autonomy.platform.x86_64` | amd64，开发与 CI |
| `nvidia` | `autonomy.platform.x86_64.nvidia` | gpu 与 Isaac，Isaac Sim 场景 |
| `aarch64` | `autonomy.platform.aarch64` | arm64 原生构建 |

| profile | 作用 |
|---|---|
| `webrtc` | 端口 49100/udp+tcp，`LIVESTREAM=2` |
| `navrl` | 基于 webrtc，容器名 `SpaceHero-navrl` |
| `isaac-kit` | `keep_entrypoint: true` |
| `cross` | `CMAKE_TOOLCHAIN_FILE=/opt/cross/toolchain.cmake` |

`cross` profile 需要 `SYSROOT_DIR` 指向板端 rootfs。

**宿主机，工作区根目录。**

```bash
python3 src/autonomy/docker/run_autonomy.py --list-configs
python3 src/autonomy/docker/run_autonomy.py -p x86_64 -n yes
```

**宿主机，另开一个终端。**

```bash
docker exec -it SpaceHero bash
```

手写 `docker run` 时必须带共享内存与挂载，否则容器里看不到当前工作区：

```bash
docker run --rm -it \
  --ipc=private --shm-size=8g \
  -v "$AUTONOMY_ENV":/workspace/autonomy -w /workspace/autonomy \
  autonomy.platform.x86_64.nvidia bash
```

进容器后用 `df -h /dev/shm` 核对容量。默认 64 MB 时，小消息正常、点云失败。`--publish 5005:5005` 只映射端口。容器内 `grpc.host` 仍是 `127.0.0.1` 时，外面依然连不上。

## 板端交叉与批量部署

板端也在容器里交叉编译。`--build` 单独使用时默认走 rockship，并执行 `cmake --preset jdr-board`。桌面全量不加这个开关。

| 阶段 | 在哪做 | 产物 |
|---|---|---|
| 采集 sysroot | 参考板 | rootfs 与预置目录 |
| `plan` 预检 | 控制机 | inventory、SSH、架构、磁盘 |
| `cross-build` | 控制机 | 增量编译缓存 |
| 制品 | 控制机 | `tar.gz` 与 SHA-256 |
| `cross-release` | 目标机 | 安装到 `/opt/autonomy` |
| `verify` / 回滚 | 目标机 | 健康探针；失败即还原并复检 |

前四段在控制机，后两段打到目标机。`cross-build` 与 `cross-release` 共用同一构建。

**宿主机，工作区根目录。**

```bash
SYSROOT_DIR=/path/to/rootfs python3 src/autonomy/docker/run_autonomy.py \
  -p nvidia --profile cross --build
```

脚本会挂载 `docker/cross/toolchain.cmake` 和 rootfs，在 nvidia 镜像里编译到 `build/jdr-board`。日志应出现 `Built target`。`CMAKE_FIND_ROOT_PATH_MODE_PROGRAM` 必须是 `NEVER`：`protoc` 要在容器里执行，不能从 sysroot 取。工具链 glibc 不得高于板端。构建目录放本地盘，不放 NFS。

默认行为：在 `ansible/` 目录执行 `./deploy.sh <模式> <环境> -l <主机或组>`。省略模式即 `full`。入口与 12 种模式如下。

| 阶段 | 模式 | 约束 |
|---|---|---|
| 预检 | `style` / `check` / `plan` | 不改目标机 |
| 构建 | `build` / `release` / `cross-build` | 出制品 |
| 分发 | `deploy` / `full` / `cross-release` | 激活版本 |
| 验证 | `verify` / `push` / `restart` | 健康检查失败则停批 |

同一把 `.deployment-lock` 管住发布、配置与重启。健康检查失败时停批，有旧健康记录才自动回滚。

| 模式 | 做什么 | 是否改动目标机 |
|---|---|---|
| `style` | clang-format 检查 | 否 |
| `check` | 查系统、架构、磁盘 | 否 |
| `plan` | 只读预检 | 否 |
| `build` | 目标机编译并安装 | 是 |
| `full` | 构建或部署，再配服务 | 是 |
| `release` | 用已有容器编译、打包、部署 | 是 |
| `cross-build` | 控制机交叉编译并打包 | 否 |
| `cross-release` | 交叉编译后发布 | 是 |
| `deploy` | 分发已有归档并激活 | 是 |
| `push` | 只同步配置 | 是 |
| `restart` | 重启 systemd 服务 | 是 |
| `verify` | 只读核对版本与健康 | 否 |

| 目录 | 内容 | 数量 |
|---|---|---|
| `inventory/` | 五套环境 | 5 组 |
| `playbooks/` | `site`、`application`、`production`、`sim`、`staging`、`version_lock` 等 | 6 个 |
| `roles/` | 预检、构建、制品、配置、服务、运行引导等 | 10 个 |

**宿主机，`ansible/` 目录。**

```bash
cd ansible
./deploy.sh plan robots -l robot01 -R vars/release-cross.yml
./deploy.sh cross-release robots -l robot01 -K --incremental
./deploy.sh verify robots -l robot01
```

`plan` 通过再发布。`verify` 应包含安装版本、服务状态与探针结果。板上用 `ldd` 看有没有 `not found`。

## 参数

### 编译开关

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `CMAKE_BUILD_TYPE` | CMake STRING，`Release` | 优化级别 | 设成 Debug 全量构建慢数倍 |
| `CMAKE_PREFIX_PATH` | CMake 变量，空 | 前缀层查找入口 | 找不到 protobuf/gRPC |
| `BUILD_GRPC` | CMake BOOL，ON | bridge 与 gRPC | 关了则没有 `autonomy.bridge` |
| `BUILD_AUTOVIZ` | CMake BOOL，ON | 可视化 | 关了不生成 autoviz |
| `BUILD_TOOLS` | CMake BOOL，ON | 工具目标 | 关了工具不可用 |
| `BUILD_TEST` | CMake BOOL，OFF | 单元测试 | 打开会拉长构建 |
| `BUILD_DOCS` | CMake BOOL，OFF | Sphinx 文档 | 打开需要 Sphinx |
| `BUILD_PROMETHEUS` | CMake BOOL，OFF | 指标导出 | 打开需要 prometheus-cpp |
| `BUILD_<FEATURE>` | CMake BOOL option，见上表 | 是否编周边 | 关掉对应能力后相关进程不存在 |
| `AUTONOMY_BUILD_MODULES` | CMake STRING，空 | 显式模块列表 | 解析为空时产物为空 |
| `AUTONOMY_BUILD_DIR` | 路径，`$ROOT/build` | 构建产物目录 | colcon 工作区要指到工作区的 `build` |
| `AUTONOMY_INSTALL_PREFIX` | 路径，自动推断 | 安装前缀 | 与 `~/.local` 混用出现两套依赖 |
| `AUTONOMY_CONFIG_DIR` | 路径，`~/.autonomy/config` | 用户配置根 | 指错时读到别处配置 |
| `AUTONOMY_SETUP_QUIET` | `0` / `1`，默认 `0` | 是否打印摘要 | 无功能影响 |
| `AUTONOMY_SETUP_ROS` | `0` / `1`，默认 `0` | 是否叠加 ROS | 无 ROS 时会告警 |

### 容器启动

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--platform` | str，按 profile 推断 | 选镜像 | 架构不符时镜像无法运行 |
| `-p/--platform` | str，按 profile 推断 | 覆盖平台 | 与宿主架构不符时无法运行 |
| `--profile` | str，`default` | 场景：`webrtc` / `navrl` / `isaac-kit` / `cross` | 写错名字时找不到配置 |
| `--list-configs` | flag，关 | 列出平台与 profile | 无副作用 |
| `--build` | flag，关 | 进容器后按预设编译一次 | 只构建镜像不等于编译产物 |
| `-n/--nvidia` | choices `auto`/`yes`/`no`，`auto` | 是否直通 GPU | 强制 `yes` 但没装驱动时启动失败 |
| `--force-recreate` | flag，关 | 强制重建容器 | 会丢掉容器内的临时改动 |
| `--keep-isaac-entrypoint` | flag，关 | 保留 Isaac 镜像入口点 | 只对 NVIDIA 衍生镜像有效 |
| `--data-volume` / `--datasets` | append / str，空 | 挂载数据卷与数据集 | 路径不存在时容器里是空目录 |
| `-P/--publish` | append，默认已含 8765/8766/5173 | 端口映射 | `--network=host` 时 docker 忽略它 |
| `--network` | str，默认 `host` | 网络模式 | 要端口映射必须改成 bridge |
| `-v` | docker flag，宿主路径:容器路径 | 源码挂载 | 不挂载时编的是镜像里的旧代码 |
| `--ipc` | docker flag，取 `private` | 独立 IPC 命名空间 | 用 `shareable` 时信号量互相污染 |
| `--shm-size` | docker flag，取 `8g` | `/dev/shm` 上限 | 默认 64 MB，大包通道失败 |
| `--as-host-user` | flag，关 | 以宿主 uid:gid 进入 | 产物归 root |

### 交叉与部署

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `cross_profile` | YAML 字符串，`rockchip-rk3588-ubuntu2204` | 目标平台 | 与 sysroot 不匹配时 ABI 错 |
| `install_prefix` | YAML 路径，`/opt/autonomy` | 安装位置 | 与 systemd 单元路径不一致 |
| `SYSROOT_DIR` | 环境变量，未设置 | 工具链读的 sysroot | 报 `SYSROOT_DIR is not set` |
| `-l PATTERN` | 字符串，无默认 | 选主机或组 | `cross-release` 漏填会拒绝发布 |
| `-K` | 开关，缺省关 | 提示输入 sudo 密码 | 无密码提权时任务中断 |
| `-I` | 开关，缺省关 | 增量构建或差分传输 | 基线不一致时回落完整包 |
| `-m NAME` | 字符串，可重复 | 选模块 | 与基线搭配不当会拒绝发布 |
| `-R FILE` | 路径，按构建类型取默认 | 指定构建配置 | 默认原生 `vars/release.yml`、交叉 `vars/release-cross.yml` |
| `-C` / `-D` | 开关，缺省关 | 检查模式与差异预览 | 仅对支持检查模式的任务生效 |
| `artifact_dir` | YAML 路径，`~/.autonomy/artifacts` | 制品目录 | 空间不足时打包失败 |
| `sysroot.host` / `sysroot.user` | YAML 字符串，未设置 | 从哪台板采 rootfs | 首次无预置 sysroot 时必需 |
| `sysroot.refresh` | YAML bool，false | 是否强制重采 sysroot | 永久开着会让每次构建都拉一遍 |
| `AUTONOMY_CROSS` | 环境变量，`cross` profile 下为 `1` | 标记交叉构建 | 缺省时部分脚本按宿主处理 |

## 失败模式

按阶段从上到下查。上面先过，再往下看。

| 阶段 | 命令 | 看什么 |
|---|---|---|
| 工具链 | `cmake --version \| head -1` | 版本是否满足 |
| 前缀层 | `ls /usr/local/lib/cmake \| head -3` | 依赖是否安装 |
| 工程层 | `ls build/autonomy/lib \| head -3` | 是否已构建 |
| 会话层 | `echo "$AUTONOMY_BUILD_DIR"`、`which -a autonomy.planning` | 是否已注入环境 |
| 运行期 | `ldd "$(which autonomy.planning)" \| grep -c "not found"` | 缺库数量应为 0 |

```bash
cmake --version | head -1
ls /usr/local/lib/cmake | head -3
ls build/autonomy/lib | head -3
echo "$AUTONOMY_BUILD_DIR"; which -a autonomy.planning
ldd "$(which autonomy.planning)" | grep -c "not found"
```

| 现象 | 原因 | 处理 |
|---|---|---|
| 配置一行报错就停 | 首个缺依赖 | 装该依赖后重跑 |
| `-DBUILD_PLANNING=OFF` 无效 | 域开关前缀是 `AUTONOMY_BUILD_` | 改用 `AUTONOMY_BUILD_PLANNING` |
| 构建成功但没有产物 | 模块列表解析为空 | 检查打印的 domains 列表 |
| 命令存在但跑的是旧版 | `build/bin` 排在前面 | 用 install 布局重新 source |
| 点云通道失败 | `/dev/shm` 太小 | `--shm-size=8g --ipc=private` |
| 产物归 root | 未加 `--as-host-user` | 加上并重建容器 |
| 板上报缺符号 | 交叉工具链 glibc 比板端新 | 换同源 SDK / 重新采 sysroot |
| `SYSROOT_DIR is not set` | 未挂载 rootfs | 挂 `<rootfs>:/sysroot:ro` |
| 提示已有部署在进行 | 遗留 `.deployment-lock` | 看 `owner.json` 后清理 |
| 只切了版本链接仍异常 | `/etc/autonomy` 没恢复 | 跑 `restore_config.py` 再重启 |

判断开关实际值看容器里构建目录中的 `CMakeCache.txt`。`ldd` 要用真实域进程，如 `autonomy.planning`。

下一章：[运行部署指南](../02_Run/00_guide.md)。
