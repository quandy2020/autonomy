# 快速指南

目标：从零到「进程起得来、通道有数据、能看到位姿」。全程约 30 分钟，首次编译占大头。

不追求跑通全部功能。跑通一个最小闭环，比全量编译失败三次更有价值。

![五步最小闭环与每步的验收物](images/fig_quickstart_steps.png)

依次是编译、加载环境、准备目录、启动、验证。前一步的验收物没出现，就别进下一步。

## 先备好环境

| 项 | 要求 | 检查命令 | 期望 |
|---|---|---|---|
| 系统 | Linux x86_64 或 ARM64 | `uname -m` | `x86_64` 或 `aarch64` |
| 编译器 | GCC 11+ 或 Clang 14+ | `g++ --version` | 版本号 ≥ 11 |
| 构建 | CMake 3.22+，Ninja | `cmake --version` | 版本号 ≥ 3.22 |
| 磁盘 | 源码加构建目录预留 8 GB | `df -h .` | 剩余 ≥ 8G |

依赖装一次就够，装到 `/usr/local`（约 10–20 分钟）：

```bash
python3 scripts/install_dependencies.py --profile full --skip-installed
```

拉源码必须带子模块，否则 `autolink` 与 `automsgs` 是空目录，编译会在链接阶段炸：

```bash
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd autonomy
git submodule status | wc -l    # 0 说明没拉到，回去补 --recurse-submodules
```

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

第一次接触仓库就停在这一步，别急着编全量。`autonomy-minimal` 只含基础域，
能验证编译器、protobuf 与链接是否正常。

构建日志里打印的是**库目标名**（下划线），不是二进制名：`autonomy.transform` 是别名
`autonomy::transform`，可执行文件才叫 `autonomy.<domain>`。三者对不上时，去
`autonomy/<domain>/CMakeLists.txt` 看 `autocmake_library` 的第一个参数。

确认工具链没问题后，再按需要换范围：

```bash
./autonomy.sh build --cmake -m planning,control,localization
```

| preset | 包含内容 | 典型耗时 |
|---|---|---|
| `autonomy-minimal` | common、transform、vehicle、map 等基础域 | 3–6 分钟 |
| `release` | 核心业务域，关测试与可视化 | 10–20 分钟 |

## 环境与目录

源码树内编译时，每开一个新 shell 都要 source 一次；脚本幂等，重复 source 不会污染 `PATH`：

```bash
source scripts/setup_environment.bash
which autolink        # 应指向 build/ 下的产物
```

装到前缀后改为 source 安装产物：

```bash
./autonomy.sh install --cmake --prefix "$PWD/install"
source install/share/autonomy/setup.bash
```

启动文件要求工作目录是仓库根，并要求 `data/maps` 存在：

```bash
cd "$(git rev-parse --show-toplevel)"
mkdir -p data/maps
export PATH="$PWD/build/bin:$PATH"
```

`data/maps` 存 `*.pbstream` 地图。读不到时不会静默降级，启动阶段就 `CHECK` 失败：

| 情形 | 原文 |
|---|---|
| 文件后缀不是 `.pbstream` | `State file must be a .pbstream file.` |
| 文件不存在或不可读 | `Failed to open proto stream '<path>'.` |

看到这两句就去查路径，不要查 SLAM 算法。

## 启动与验证

```bash
autolink launch start autonomy/system/launch/autonomy.launch
```

这条命令**占住当前终端**（前台跑，Ctrl-C 停全部模块）。起来的标志是三行日志：

```text
[autolink_launch_12345] INFO Launch file [autonomy/system/launch/autonomy.launch]
[autolink_launch_12345] INFO Load module [monitor] binary: [...], respawn_limit: [3]
[autolink_launch_12345] INFO Start process [autonomy.monitor] successfully. pid: 12346
```

九个模块依次起：`monitor`、`recorder`、`localization`、`audio`、`perception`、
`control`、`planning`、`task`、`bridge`。`recorder` 只做旁路取证，不参与控制回路。
它**不**启动底盘驱动与仿真，二者需另起，见 [运行部署](../02_Run/00_guide.md)。

已知差异：CMake 构建不产出 `autonomy.perception` 二进制，该目录只有库与回放、桩等程序，
主感知链路由 `perception.dag` 驱动。默认 launch 里这一项会启动失败并进入 respawn，
核心链路（定位 → 规划 → 控制 → 任务）不受影响；需要感知时先单独验证该模块。

另开一个终端（同样 source 过环境）做两件事：

```bash
autolink launch list     # 看到 mainboard 进程
autolink launch stop     # 不用了就把模块停掉，避免占通道与端口
```

```bash
autolink channel list -v
```

期望首行是 `The number of channels is: NN`，下面能看到四类名字与类型：
`/tf`、`/odom`、代价地图、`/cmd_vel`、任务状态之类。

```bash
autolink channel echo /odom      # 位姿与速度在动
autolink channel hz /cmd_vel     # 控制频率，静止时也应有 20 Hz 左右
```

位姿数值静止时应稳定在厘米与零点几度以内；`hz` 长时间为 0 说明那一路没在发。

把上面几步固化成脚本，上车前自检时直接跑：

```bash
set -euo pipefail
source "$(git rev-parse --show-toplevel)/scripts/setup_environment.bash"
mkdir -p data/maps
export PATH="$PWD/build/bin:$PATH"
autolink node list | grep -q autonomy || { echo "no nodes"; exit 1; }
echo "stack alive"
```

## 卡住了查这里

| 现象 | 先看哪里 | 处理 |
|---|---|---|
| `automsgs` 目录为空 | `ls automsgs` | `git submodule update --init --recursive` |
| 链接报 `undefined reference to google::protobuf` | `protoc --version` | 用 `scripts/install_dependencies.py` 装仓库指定版本 |
| 启动即退出，日志提示缺 `conf/*.pb.txt` | `pwd` | `cd` 到仓库根，或补 `AUTONOMY_CONFIG_DIR` |
| `autolink: command not found` | `which autolink` | 重新 source，再检查 `PATH` |
| 进程起来了但没有位姿 | `autolink channel hz /odom` | 放 `data/maps/*.pbstream`，或改用仿真启动 |
| 两个 launch 同时起，通道重复 | `autolink launch list` | `launch stop` 掉多余的那份，只留一个入口 |
