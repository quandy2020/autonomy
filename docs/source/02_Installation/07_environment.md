# 环境配置

环境脚本把「构建了什么」变成「当前 shell 能用什么」。它只做四件事：判断布局、导出变量、把 bin/lib
前置进搜索路径、顺带创建用户目录。做错的表现都很像——命令存在却执行失败，或执行的是旧版本。

## 问题与适用场景

同一份脚本要同时服务两种情形：直接在源码树里构建（产物在 `build/<preset>/bin`），以及 `cmake --install`
之后（产物在 `<prefix>/bin`）。两者的 PATH 目标完全不同，混在一起会让「源码构建的旧二进制盖住
安装的新二进制」。脚本用「自己所在位置」判断布局，从而给出确定的答案。

| 场景 | 用哪个脚本 | 布局 |
|---|---|---|
| 在仓库里开发 | `source scripts/setup_environment.bash` | `source` |
| 安装后使用 | `source <prefix>/share/autonomy/setup.bash` | `install` |
| 同一 shell 里切换 | 先 install 版，再 source 一次即可 | 脚本会清理残留的 `build/bin` |
| CI 脚本 | 加 `AUTONOMY_SETUP_QUIET=1` | 不打印摘要 |

## 布局判定

![脚本按自身路径定位仓库，不依赖任何环境变量](images/fig_env_resolve.png)

判定只看脚本自己的路径，不看任何环境变量：

$$
\text{layout}=\begin{cases}
\text{install} & \text{目录名为 autonomy 且父目录为 share}\\
\text{source} & \text{其余}
\end{cases}
$$

对应的两条路径是 `<prefix>/share/autonomy/setup.bash` 与 `<repo>/scripts/setup_environment.bash`。
这条判定是硬编码的：把脚本拷到别处再 source 会被当成源码树。

| 布局 | `AUTONOMY_BUILD_DIR` | bin 候选 | lib 候选 |
|---|---|---|---|
| `source` | `$ROOT/build`（可覆盖） | `build/bin`、`build/autonomy/bin` | 对应 lib |
| `install` | 强制置空 | 只有 `<prefix>/bin` | 只有 `<prefix>/lib` |

`install` 布局会把 `AUTONOMY_BUILD_DIR` 清空并 unset，同时从 `PATH` 里剔除所有 `*/build/bin` 与
`*/build/autonomy/bin` 条目——这就是「装了新版却仍在跑旧二进制」的根治手段。

## 四个变量

| 变量 | 取值 | 谁读它 |
|---|---|---|
| `AUTONOMY_ROOT` | 布局根 | 脚本内部、`AUTONOMY_ENV` |
| `AUTONOMY_PATH` | 有 `AUTONOMY_INSTALL_PREFIX` 时取它，否则取 `AUTONOMY_ROOT` | `LoadModuleConf` 的 `AutonomyWorkRoot()` |
| `AUTONOMY_BUILD_DIR` | `source` 布局下 `$ROOT/build` | bin/lib 候选 |
| `AUTONOMY_PREFIX` | 等于 `AUTONOMY_PATH` | 旧脚本兼容 |

`AUTONOMY_PATH` 是配置查找五道闸里最后一段的起点：`AutonomyWorkRoot()` 先看这个变量，没有再退到
可执行文件的安装前缀，最后才退到编译期写入的目录。因此在源码树下 source 之后，配置文件会从
`$ROOT/autonomy/<模块>/conf/` 命中。

## 还有一个副作用

脚本会创建用户目录，这一步容易被忽略但确实发生：

```bash
mkdir -p "${AUTONOMY_CONFIG_DIR}" \\
  "${HOME}/.autonomy"/{maps,models,records,artifacts,cache,runtime}
```

也就是每次 source 都会确保 `~/.autonomy/` 下六个子目录存在。`AUTONOMY_CONFIG_DIR` 默认
`~/.autonomy/config`，它是配置查找的第 4 道闸。想验证这一点，删掉其中一个目录再 source 一次即可。

## 路径前置而非追加

脚本用的是「已存在则跳过、否则前置」的做法：

$$
\text{PATH}\leftarrow\begin{cases}
\text{PATH} & \text{dir}\in\text{PATH}\\
\text{dir}:\text{PATH} & \text{否则}
\end{cases}
$$

前置的原因是要让当前构建优先于系统里的同名旧版本；幂等（已存在不加）的原因是重复 source 不能
把 PATH 越堆越长。两者合起来解释了为什么「切换构建目录」需要重新开一个 shell 或用 install 布局。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[source setup] --> B{路径含 share/autonomy?}
  B -->|是| C[install 布局]
  B -->|否| D[source 布局]
  C --> E[AUTONOMY_PATH = prefix]
  D --> F[AUTONOMY_PATH = repo root]
  E --> G[PATH += prefix/bin]
  F --> H[PATH += build/bin]
  G --> I[mkdir ~/.autonomy/*]
  H --> I
  I --> J[可选 ROS overlay]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,D,I process
  class E,F,G,H data
  class B decision
  class J external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`AUTONOMY_SETUP_ROS=1` 时会尝试 source `/opt/ros/*/setup.bash`。这一步是可选的：本栈核心不依赖
ROS，只在需要与 ROS 生态互通时才打开。

## 参数

| 变量 | 默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `AUTONOMY_BUILD_DIR` | `$ROOT/build` | 构建产物目录 | 用预设时产物在 `build/<preset>`，不设就指向空目录 |
| `AUTONOMY_INSTALL_PREFIX` | 自动推断 | 安装前缀 | 与 `~/.local` 混用会出现两套依赖 |
| `AUTONOMY_CONFIG_DIR` | `~/.autonomy/config` | 用户配置根 | 指错时第 4 道闸命中别处 |
| `AUTONOMY_SETUP_QUIET` | `0` | `1` 时不打印摘要 | — |
| `AUTONOMY_SETUP_ROS` | `0` | `1` 时叠加 ROS 环境 | 无 ROS 时会告警 |

`AUTONOMY_BUILD_DIR` 是最常被忽略的一个：用 `cmake --preset release` 时产物在 `build/release`，
而脚本默认找 `build`，两者不同。用预设构建时应当显式指定：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
```

## 使用指南

源码树开发：

```bash
export AUTONOMY_BUILD_DIR="$PWD/build/release"
source scripts/setup_environment.bash
```

安装后使用（推荐，路径稳定）：

```bash
source /usr/local/share/autonomy/setup.bash
```

确认当前 shell 指向哪套：

```bash
which autonomy.planning          # 应当是期望的那一份
python3 -c "import os; print(os.environ['AUTONOMY_PATH'])"
```

第一条命令输出 `build/.../bin/autonomy.planning` 说明是源码布局；输出 `/usr/local/bin/...` 说明是
install 布局。判断「跑的是旧版本」时先看这一行。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 命令存在但跑的是旧版 | `build/bin` 排在 `prefix/bin` 前 | 用 install 布局重新 source |
| `AUTONOMY_PATH` 指向错 | `AUTONOMY_INSTALL_PREFIX` 残留 | `unset` 后重新 source |
| 配置找不到 | `AUTONOMY_PATH` 与配置实际位置不符 | 显式设 `AUTONOMY_PATH` |
| PATH 越来越长 | 手工 export 而非 source 脚本 | 用脚本，它是幂等的 |
| `~/.autonomy` 不存在 | 从未 source 过 | source 一次即可创建 |
| ROS 相关库找不到 | 未开 `AUTONOMY_SETUP_ROS` | 设为 1 再 source |

## 小结

环境脚本按「自己所在位置」判断布局：`share/autonomy/` 下是 install，否则是源码树。四个变量里
`AUTONOMY_PATH` 最要紧——它是配置五道闸最后一段的起点。install 布局会清掉 `build/bin` 残留，
这是解决「旧二进制盖住新二进制」的关键。

## 延伸阅读

- 配置五道闸的细节：[配置管线](../05_Framework/04_configuration.md)
- 产物在哪个目录：[编译与模块化](06_build.md)
- 板端部署：[嵌入式板端](09_embedded_board.md)

接下来读：[安装故障排查](08_troubleshooting.md)。
