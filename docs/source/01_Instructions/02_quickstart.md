# 快速上手

目标：从零到「进程起得来、通道有数据、能看到位姿」。全程约 30 分钟，首次编译占大头。

不追求跑通全部功能。跑通一个最小闭环，比全量编译失败三次更有价值。

## 前置条件

| 项 | 要求 | 检查命令 |
|---|---|---|
| 系统 | Linux x86_64 或 ARM64 | `uname -m` |
| 编译器 | 支持 C++20 的 GCC 11+ 或 Clang 14+ | `g++ --version` |
| 构建 | CMake 3.22+，Ninja | `cmake --version` |
| 依赖 | protobuf、gRPC（可选）、Eigen | 由安装脚本处理，见 [02 安装](../02_Installation/00_guide.md) |
| 磁盘 | 源码加构建目录预留 8 GB | `df -h .` |

源码必须递归拉取子模块，否则 `autolink` 与 `automsgs` 是空目录：

```bash
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd autonomy
```

## 步骤

![五步最小闭环与每步的验收物](images/fig_quickstart_steps.png)

五个步骤串行执行，前一步的验收物没出现就不要进入下一步；右侧列出五种常见卡点的
第一现场，比逐个翻日志快。

### 选择编译范围

仓库提供三个 CMake preset，差别只在开关取值：

| preset | 包含内容 | 用途 | 典型耗时 |
|---|---|---|---|
| `autonomy-minimal` | common、transform、vehicle、map 等基础域 | 只验证工具链与契约 | 3–6 分钟 |
| `release` | 核心业务域，关测试与可视化 | 上车镜像 | 10–20 分钟 |
| `jdr-board` | 板端裁剪配置 | 嵌入式目标 | 依板卡而定 |

第一次接触仓库，先跑 `autonomy-minimal`。它能验证编译器、protobuf 与链接是否正常，
又不至于因为视觉依赖失败而卡住。

```bash
cmake --preset autonomy-minimal
cmake --build --preset autonomy-minimal -j"$(nproc)"
```

期望末尾出现类似输出，且没有 `error:`：

```text
[100%] Built target autonomy_transform
[100%] Built target autonomy_vehicle
```

构建日志里打印的是**库目标名**（下划线），不是二进制名。二进制与别名用的是另一种写法：
`autonomy.transform` 是别名 `autonomy::transform`，可执行文件才叫 `autonomy.<domain>`。三者
对不上时先去 `autonomy/<domain>/CMakeLists.txt` 看 `autocmake_library` 的第一个参数。

需要按域自由组合时，用 `autonomy.sh` 的 CMake 通道：

```bash
./autonomy.sh build --cmake -m planning,control,localization
```

### 加载环境

源码树内编译，每次新开 shell 都要 source 一次；脚本幂等，重复 source 不会污染 `PATH`：

```bash
source scripts/setup_environment.bash
```

安装到前缀后，改 source 安装产物：

```bash
./autonomy.sh install --cmake --prefix "$PWD/install"
source install/share/autonomy/setup.bash
```

验证：`which autonomy.planning` 应指向上一步的产物目录。

### 准备运行目录

启动文件要求仓库根作为工作目录，并要求两个目录存在：

```bash
mkdir -p data/maps
export PATH="$PWD/build/bin:$PATH"
```

`data/maps` 存放 `*.pbstream` 地图。读不到时不会静默降级，而是在启动阶段就停下：

| 情形 | 原文 |
|---|---|
| 文件后缀不是 `.pbstream` | `State file must be a .pbstream file.` |
| 文件不存在或不可读 | `Failed to open proto stream '<path>'.` |

两条都是 `CHECK` 失败，进程直接中止而不是返回错误码；
看到这两句就去查路径，不要查 SLAM 算法。

### 启动最小栈

```bash
autolink launch start autonomy/system/launch/autonomy.launch
```

该文件按层拉起九个模块：`monitor`、`recorder`、`localization`、`audio`、`perception`、
`control`、`planning`、`task`、`bridge`。其中 `recorder` 只做旁路取证，不参与控制回路。
它**不**启动底盘驱动与仿真，二者需另起，见 [04 运行部署](../04_Running/00_guide.md)。
已知差异：CMake 构建不产出名为 `autonomy.perception` 的可执行文件，该目录只提供库以及
回放、桩、房间分割等程序（见 `autonomy/perception/CMakeLists.txt` 的 `autocmake_binary`
列表），主感知链路由 `perception.dag` 驱动。默认 launch 里这一项会启动失败并进入 respawn，
核心链路（定位 → 规划 → 控制 → 任务）不受影响；运行时表现尚未实测，需要感知时先单独
验证该模块。

### 验证

新开一个终端，同样 source 环境后：

```bash
autolink node list
autolink channel list
```

期望看到至少四类名字：定位位姿、地图或代价地图、控制指令、任务状态。位姿通道用
`autolink channel echo <name>` 观察，静止时数值应稳定在厘米与零点几度以内。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `automsgs` 目录为空 | 未拉子模块 | `git submodule update --init --recursive` |
| 链接报 `undefined reference to google::protobuf` | 系统 protobuf 版本与仓库不一致 | 用 `scripts/install_dependencies.py` 装仓库指定版本 |
| 启动即退出，日志提示缺少 `conf/*.pb.txt` | 未在仓库根启动 | `cd` 到仓库根，或补 `AUTONOMY_CONFIG_DIR` |
| `autolink: command not found` | 未 source 或未加入 `PATH` | 重新 source，检查 `which autolink` |
| 进程起来了但没有位姿 | 地图缺失或初始位姿未给 | 放入 `data/maps/*.pbstream`，或改用仿真启动 |
| 两个 launch 同时起，通道重复 | 同一个域被启动两次 | 只保留一个入口，见 [04 运行](../04_Running/00_guide.md) |

## 最小验证脚本

把上面几步固化成脚本，便于上车前自检：

```bash
set -euo pipefail
source "$(git rev-parse --show-toplevel)/scripts/setup_environment.bash"
mkdir -p data/maps
export PATH="$PWD/build/bin:$PATH"
autolink node list | grep -q autonomy || { echo "no nodes"; exit 1; }
echo "stack alive"
```

## 小结

快速上手只做三件事：用最小 preset 验证工具链、source 环境让二进制可见、用 launch 起
一个最小栈并用命令行确认通道有数据。任何一步失败，先看对照表，不要改代码。

## 延伸阅读

- 依赖安装细节：[02 安装](../02_Installation/00_guide.md)
- 多进程拓扑与端口：[04 运行部署](../04_Running/00_guide.md)
- 通道命令行完整参数：[03 通信层](../03_Communication/00_guide.md)

接下来读：[架构与能力](03_system_architecture.md)。
