# 快速安装

目标：在一块干净的 x86_64 Ubuntu 上，从克隆到「二进制可用、环境可见」，中途不换机器、
不跳步。首次执行包含第三方源码编译，通常 40 到 90 分钟。


想先看清依赖清单再动手，只跑第三步的 `--list` 即可，不会安装任何东西。

## 六步全貌

![六步安装与每步的产物](images/fig_install_steps.png)

六步是三对：第一、二步确定输入（工具版本与源码完整性），第三、四步确定前缀（看清单再
落地安装），第五、六步确定产物（编出来、注入当前 shell）。顺序不能交换，尤其是第四步
与第五步之间，前缀没装完就编，失败会推迟到链接期。

右上是两个 profile 的分工，右下说明两个构建目录可以并存：`autonomy-minimal` 与 `release`
各有自己的构建目录，切换时只改 `AUTONOMY_BUILD_DIR` 再 source 一次。

## 前置检查

动手之前先确认三件事，缺一项就先补，不要在安装中途才发现：

```bash
cmake --version | head -1      # 需要 3.22 或更高
ninja --version                # 需要存在
python3 --version              # 需要 3.10 或更高
```

磁盘与内存：源码加构建目录预留 8 GB，第三方前缀额外预留 3 GB。多核机器建议 8 核以上，
第三方编译会并行。

## 拉取源码

本仓库通过子模块引入 `autolink` 与 `automsgs`，遗漏子模块会出现「目录是空的但编译不报错」
这类难查问题：

```bash
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd autonomy
```

已有克隆的话，用一条命令补齐：

```bash
git submodule update --init --recursive
```

## 安装依赖

依赖脚本以三个文件为事实来源：对应架构的 Dockerfile、顶层 `CMakeLists.txt`、
`docker/install` 下的第三方安装脚本。先看清单：

```bash
python3 scripts/install_dependencies.py --list
```

确认无误后正式安装。`--skip-installed` 让脚本跳过前缀里已有的工件，重复执行安全：

```bash
python3 scripts/install_dependencies.py --profile full --skip-installed
```

两种 profile 的区别：

| profile | 适用于 | 差异 |
|---|---|---|
| `full` | 桌面、CI | 含可视化相关依赖（Ogre、Assimp） |
| `board` | 无头 ARM 板卡 | 关闭可视化依赖，减少体积 |

脚本默认按架构选择 profile：aarch64 用 `board`，其余用 `full`。安装过程需要 sudo，
因为要把第三方装进 `/usr/local`；前缀可改，但改了就不要再混用默认前缀。

## 构建最小预设

第一次构建用最小预设，它只包含基础域，能在几分钟内验证工具链、protobuf 与链接是否正常：

```bash
cmake --preset autonomy-minimal
cmake --build --preset autonomy-minimal -j"$(nproc)"
```

期望末尾出现类似输出，且没有 `error:`：

```text
[100%] Built target autonomy_transform
[100%] Built target autonomy_vehicle
```

日志里是库目标名（下划线），与二进制 `autonomy.<domain>`、别名 `autonomy::transform` 是三种
不同的写法。对不上时以 `autonomy/<domain>/CMakeLists.txt` 里 `autocmake_library` 的第一个
参数为准。

最小预设的产物在 `build/autonomy-minimal/` 下，不是 `build/` 根目录，这一点会影响下一步。

## 注入环境

预设把产物放在自己的子目录，所以 source 时必须告诉脚本构建目录在哪：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/autonomy-minimal"
source scripts/setup_environment.bash
```

脚本幂等，重复 source 不会累积 `PATH`。加载成功时会打印一段摘要，包含构建目录、
安装前缀与配置文件根目录。

## 验证

三条命令，逐条确认：

```bash
which autolink
autolink --help | head -12
ls build/autonomy-minimal/lib | head -5
```

第一条第应指向 `build/autonomy-minimal/bin/autolink`；第二条应列出子命令分组；第三条
应看到 `libautolink.so` 与若干 `libautonomy_*`。三项都对，安装阶段即完成。

要开始实际开发，再构建完整预设：

```bash
cmake --preset release
cmake --build --preset release -j"$(nproc)"
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
```

两个构建目录互不覆盖，可以同时存在，切换时只需改 `AUTONOMY_BUILD_DIR` 再 source。

## 失败模式

| 现象 | 阶段 | 原因 | 处理 |
|---|---|---|---|
| `Could NOT find Protobuf` | 前缀层 | 第三方未装完或前缀不匹配 | 重跑依赖脚本，带 `--skip-installed` |
| configure 报 `FATAL` 提示缺某域 | 工程层 | 域开关依赖未满足 | 打开提示的 `AUTONOMY_BUILD_*` 或关掉依赖方 |
| 链接报 `undefined reference` 且符号属 glog / gflags | 前缀层 | 系统包与源码版本混用 | 清理 apt 冲突包，重装前缀 |
| `ninja` 被 OOM kill | 工程层 | 并行度超过内存 | 降到 `-j2` 或 `-j4` |
| `autolink: command not found` | 会话层 | 未 source 或构建目录不对 | 设 `AUTONOMY_BUILD_DIR` 后重新 source |
| 启动报 `error while loading shared libraries` | 会话层 | `LD_LIBRARY_PATH` 未包含产物目录 | 重新 source，确认变量已导出 |
| 子模块目录为空 | 拉取阶段 | 未递归克隆 | `git submodule update --init --recursive` |

## 一键自检脚本

把验证步骤固化，便于新机器与 CI 复用：

```bash
set -euo pipefail
export AUTONOMY_BUILD_DIR="$PWD/build/autonomy-minimal"
source scripts/setup_environment.bash
test -x "$AUTONOMY_BUILD_DIR/bin/autolink"
autolink --help >/dev/null
echo "install ok"
```

## 小结

快速安装的六步顺序不能换：子模块决定源码完整性，依赖决定前缀层，预设决定工程层，
环境脚本决定会话层。每一步都有可观察的验收物，失败时按对照表定位到阶段，而不是重装。

## 延伸阅读

- 依赖脚本的参数全表：[依赖安装](04_dependencies.md)
- 预设与域开关：[编译与模块化](06_build.md)
- 环境变量含义：[环境配置](07_environment.md)

接下来读：[系统要求](03_system_requirements.md)。
