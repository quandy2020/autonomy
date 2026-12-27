# 快速安装

目标：在一台干净的 x86_64 Ubuntu 上，从克隆到「二进制可用、环境可见」，中途不换机器、不跳步。
首次执行含第三方源码编译，通常 40 到 90 分钟。想先看清单不动手，只跑 `--list`，它不装任何东西。

![六步安装与每步的产物](images/fig_install_steps.png)

六步是三对：工具版本与源码完整性定输入，看清单再落地安装定前缀，编出来、注入当前 shell 定产物。
顺序不能交换，尤其第四步与第五步之间——前缀没装完就编，失败会推迟到链接期。

## 工具链与源码

三件事先确认，缺一项先补，不要装到一半才发现：

```bash
cmake --version | head -1      # 需要 3.22 或更高
ninja --version                # 需要存在
python3 --version              # 需要 3.10 或更高
```

源码加构建目录预留 8 GB，第三方前缀再留 3 GB。多核机器建议 8 核以上，第三方编译会并行。

子模块引入 `autolink` 与 `automsgs`，漏了会出现「目录空着但编译不报错」：

```bash
git clone --recurse-submodules https://github.com/quandy2020/autonomy.git
cd autonomy
```

已有克隆用一条命令补齐，返回 0 说明没拉错：

```bash
git submodule update --init --recursive
git submodule status | wc -l
```

## 装依赖

依赖脚本以三个文件为事实来源：对应架构的 Dockerfile、顶层 `CMakeLists.txt`、`docker/install`
下的第三方安装脚本。先看清单：

```bash
python3 scripts/install_dependencies.py --list
```

确认无误再装。`--skip-installed` 跳过前缀里已有的工件，重复执行安全；安装需要 sudo，因为要写
`/usr/local`，10 到 20 分钟：

```bash
python3 scripts/install_dependencies.py --profile full --skip-installed
```

| profile | 适用于 | 差异 |
|---|---|---|
| `full` | 桌面、CI | 含可视化相关依赖（Ogre、Assimp） |
| `board` | 无头 ARM 板卡 | 关掉可视化依赖，减小体积 |

脚本按架构选默认值：aarch64 用 `board`，其余用 `full`。前缀可改，但改了就不要再混用默认前缀。

## 编最小集

第一次用最小预设，它只含基础域，几分钟内验证工具链、protobuf 与链接是否正常：

```bash
cmake --preset autonomy-minimal
cmake --build --preset autonomy-minimal -j"$(nproc)"
```

期望末尾是这两行，且全程没有 `error:`：

```text
[100%] Built target autonomy_transform
[100%] Built target autonomy_vehicle
```

日志里是库目标名（下划线），和二进制 `autonomy.<domain>`、别名 `autonomy::<domain>` 是三种写法；
对不上时以 `autonomy/<domain>/CMakeLists.txt` 里 `autocmake_library` 的第一个参数为准。

产物在 `build/autonomy-minimal/`，不是 `build/` 根目录，下一步要用到这一点。

## 注入与验收

预设把产物放在自己的子目录，source 时必须告诉脚本构建目录在哪：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/autonomy-minimal"
source scripts/setup_environment.bash
```

脚本幂等，重复 source 不会累积 `PATH`；加载成功会打印构建目录、安装前缀与配置根目录。

```bash
which autolink                        # → build/autonomy-minimal/bin/autolink
autolink --help | head -12            # → 子命令分组
ls build/autonomy-minimal/lib | head -5   # → libautolink.so 与若干 libautonomy_*
```

三项都对，安装阶段就算完成。要开始实际开发，再编完整预设，两个构建目录互不覆盖：

```bash
cmake --preset release
cmake --build --preset release -j"$(nproc)"
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
```

## 失败对照

| 现象 | 阶段 | 处理 |
|---|---|---|
| `Could NOT find Protobuf` | 前缀层 | 第三方没装完或前缀不匹配，重跑依赖脚本带 `--skip-installed` |
| configure 报 `FATAL` 缺某域 | 工程层 | 打开提示的 `AUTONOMY_BUILD_*`，或关掉依赖它的域 |
| 链接报 `undefined reference`，符号属 glog / gflags | 前缀层 | apt 包与源码版混用，清冲突包后重装前缀 |
| `ninja` 被 OOM kill | 工程层 | 并行度超过内存，降到 `-j2` 或 `-j4` |
| `autolink: command not found` | 会话层 | 没 source 或构建目录不对，设 `AUTONOMY_BUILD_DIR` 后重新 source |
| `error while loading shared libraries` | 会话层 | `LD_LIBRARY_PATH` 没含产物目录，重新 source 并确认变量已导出 |
| 子模块目录为空 | 拉取阶段 | 没递归克隆，`git submodule update --init --recursive` |
