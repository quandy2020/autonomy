# 快速上手

从零到「进程起得来、通道有数据、能看到位姿」。全程约 30 分钟，首次编译占大头。依赖未装时先走[快速安装](../01_Build/01_quickstart.md)。

![五步最小闭环与每步的验收物](images/fig_quickstart_steps.png)

依次是编译、加载环境、准备目录、启动、验证。前一步验收物没出现，不要进入下一步。

## 环境与源码

| 项 | 要求 | 检查命令 | 期望 |
|---|---|---|---|
| 系统 | Linux x86_64 或 ARM64 | `uname -m` | `x86_64` 或 `aarch64` |
| 编译器 | GCC 11+ 或 Clang 14+ | `g++ --version` | 版本号 ≥ 11 |
| 构建 | CMake 3.22+，Ninja | `cmake --version` | 版本号 ≥ 3.22 |
| 磁盘 | 源码加构建目录预留 8 GB | `df -h .` | 剩余 ≥ 8G |

依赖装到 `/usr/local`，约 10–20 分钟：

```bash
python3 scripts/install_dependencies.py --profile full --skip-installed
```

拉源码必须带子模块，否则 `autolink` 与 `automsgs` 是空目录：

```bash
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd autonomy
git submodule status | wc -l
```

输出为 `0` 说明没拉到子模块，补 `git submodule update --init --recursive`。

## 编译最小集

```bash
cmake --preset autonomy-minimal
cmake --build --preset autonomy-minimal -j"$(nproc)"
```

八核机器 3–6 分钟。末尾出现下面这类行，且全文没有 `error:` 即通过：

```text
[100%] Built target autonomy_transform
[100%] Built target autonomy_vehicle
```

`autonomy-minimal` 只含基础域，用来验证编译器、protobuf 与链接。构建日志打印的是库目标名（下划线），可执行文件才叫 `autonomy.<domain>`。

工具链确认后，再按需要换范围：

```bash
./autonomy.sh build --cmake -m planning,control,localization
```

| preset | 包含内容 | 典型耗时 |
|---|---|---|
| `autonomy-minimal` | common、transform、vehicle、map 等基础域 | 3–6 分钟 |
| `release` | 核心业务域，关测试与可视化 | 10–20 分钟 |

## 环境与目录

每开一个新 shell 都要 source 一次。脚本幂等，重复 source 不会拉长 `PATH`：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/autonomy-minimal"
source scripts/setup_environment.bash
which autolink
```

`which autolink` 应指向 `build/autonomy-minimal/bin/autolink`。

启动文件要求工作目录是仓库根，并要求 `data/maps` 存在：

```bash
cd "$(git rev-parse --show-toplevel)"
mkdir -p data/maps
```

`data/maps` 存 `*.pbstream`。读不到时启动阶段直接失败：

| 情形 | 原文 |
|---|---|
| 文件后缀不是 `.pbstream` | `State file must be a .pbstream file.` |
| 文件不存在或不可读 | `Failed to open proto stream '<path>'.` |

看到这两句先查路径，不要查 SLAM 算法。

## 启动与验证

```bash
autolink launch start autonomy/system/launch/autonomy.launch
```

这条命令占住当前终端，Ctrl-C 停全部模块。起来的标志是三行日志：

```text
[autolink_launch_12345] INFO Launch file [autonomy/system/launch/autonomy.launch]
[autolink_launch_12345] INFO Load module [monitor] binary: [...], respawn_limit: [3]
[autolink_launch_12345] INFO Start process [autonomy.monitor] successfully. pid: 12346
```

九个模块依次起：`monitor`、`recorder`、`localization`、`audio`、`perception`、`control`、`planning`、`task`、`bridge`。底盘驱动与仿真需另起，见[运行部署指南](../02_Run/00_guide.md)。

CMake 构建不产出 `autonomy.perception` 二进制。默认 launch 里这一项会启动失败并进入 respawn，定位 → 规划 → 控制 → 任务不受影响。

另开一个已 source 的终端：

```bash
autolink launch list
autolink channel list -v
autolink channel echo /odom
autolink channel hz /cmd_vel
```

期望 `channel list` 首行是 `The number of channels is: NN`，并能看到 `/tf`、`/odom`、代价地图、`/cmd_vel`。静止时 `/cmd_vel` 也应有约 20 Hz。不用时执行 `autolink launch stop`。

## 失败对照

| 现象 | 先看哪里 | 处理 |
|---|---|---|
| `automsgs` 目录为空 | `ls automsgs` | `git submodule update --init --recursive` |
| 链接报 `undefined reference to google::protobuf` | `protoc --version` | 用 `scripts/install_dependencies.py` 装仓库指定版本 |
| 启动即退出，缺 `conf/*.pb.txt` | `pwd` | `cd` 到仓库根 |
| `autolink: command not found` | `which autolink` | 重新 source，并设 `AUTONOMY_BUILD_DIR` |
| 进程起来了但没有位姿 | `autolink channel hz /odom` | 放 `data/maps/*.pbstream`，或改用仿真启动 |
| 两个 launch 同时起 | `autolink launch list` | `launch stop` 掉多余的那份 |

下一步：[系统架构](02_architecture.md)。
