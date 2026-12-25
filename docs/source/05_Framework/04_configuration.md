# 配置管线

「改了配置不生效」是这一层最高频的问题。答案永远是同一句：**有另一份文件更靠前命中了。**
本页按 `ResolveModuleConfPath()` 的真实判定顺序展开，给出五道闸、最后一道闸里的六个候选路径，
以及确认「实际读了哪个文件」的方法。

## 问题与适用场景

同一份代码要能在三种位置找到配置：开发时的源码树、安装后的发布树、以及现场覆盖用的用户
目录。用一个固定路径做不到，用一堆 `if (exists(...))` 又会让顺序变成隐式约定。解析函数把
顺序写成显式的五级瀑布，任何一级命中即停，`load conf: <path>` 这行日志就是最终答案。

| 场景 | 结论 | 理由 |
|---|---|---|
| 开发调试 | 源码树即可 | 最后一道闸会命中 `autonomy/<模块>/conf/` |
| 产线部署 | 用安装树的 `share/autonomy/` | `InstalledPrefix()` 自动指向 |
| 现场临时覆盖 | 用 `AUTONOMY_CONFIG_DIR` | 显式目录优先级高于搜索列表 |
| 多版本共存 | 显式设 `AUTONOMY_PATH` | 否则可能命中编译期写入的旧路径 |
| 需要绝对确定 | `--conf=<绝对路径>` | 跳过全部五道闸 |

## 五道闸

![配置查找顺序：从显式路径到默认值，逐级回退](images/fig_conf_funnel.png)

| 顺序 | 条件 | 候选路径 |
|---|---|---|
| 1 | `conf_file` 是绝对路径，或含 `/` | 以 `AUTONOMY_CONF_PATH` 解析该路径 |
| 2 | `AUTONOMY_CONFIG_DIR` 非空 | `<CONFIG_DIR>/<module>/<file>` |
| 3 | — | `<AUTONOMY_CONF_PATH 的每个根>/<module>/conf/<file>` |
| 4 | 且第 2 道未生效 | `$HOME/.autonomy/config/<module>/<file>` |
| 5 | — | 见下文「三个根」 |

第 1 道的判定值得注意：只要参数里带 `/`（例如 `./a.pb.txt`），就不会再拼模块前缀，而是把它当
路径去解析。因此传相对路径时，当前工作目录会参与解析——这也是「本地能跑、服务里不行」的常见
原因（服务的 CWD 不是仓库根）。

第 4 道带一个互斥条件：显式设了 `AUTONOMY_CONFIG_DIR` 就不再读 `~/.autonomy/config`。这条设计
避免了「用户目录里的旧配置悄悄覆盖现场配置」。

## 三个根与两种布局

最后一道闸遍历三个根，每个根下试两种布局：

$$
\text{candidates}=\bigl\{\ r+\tfrac{\texttt{/share/autonomy/}}{}\ldots,\ r+\tfrac{\texttt{/autonomy/}}{}\ldots\ \bigr\}_{r\in R}
$$

$$
R=\bigl[\ \text{AutonomyWorkRoot}(),\ \texttt{kSourceDirectory},\ \texttt{kLibraryInstallDir}\ \bigr]
$$

其中 `AutonomyWorkRoot()` 自己还有三级退化：

| 顺序 | 来源 |
|---|---|
| 1 | 环境变量 `AUTONOMY_PATH` |
| 2 | `InstalledPrefix()`（可执行文件所在安装树） |
| 3 | 编译期写入的 `kLibraryInstallDir` |

所以最后一道闸实际是 $3\times2=6$ 个候选路径，按「根优先、布局次之」的顺序逐个 `PathExists`。
`share/` 排在源码目录之前，保证安装后的产物优先于仓库里的同名文件。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[LoadModuleConf module,file] --> B[ResolveModuleConfPath]
  B -->|命中| C[日志 load conf: path]
  C --> D[GetProtoFromFile]
  B -->|未命中| E[日志 conf not found]
  E --> F[返回 false，调用方 CHECK 退出]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A process
  class B,C,D,E data
  class F failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 用途 |
|---|---|
| `LoadModuleConf(module, file, T*)` | 载入 protobuf 文本/二进制配置 |
| `ResolveModuleConfPath(module, file, *path)` | 只解析路径，不读内容 |
| `ResolveModuleAsset(module, rel, *path)` | 解析非 proto 资产（行为树 XML、地图） |

`ResolveModuleAsset` 只是 `ResolveModuleConfPath` 的转发，语义上的区别是「这个相对路径在
`conf/` 之下」——行为树 XML、地图文件都按同一套顺序查找。

失败时的日志把两个环境变量名直接写出来：

```text
conf not found: module=control file=controller.pb.txt (set AUTONOMY_PATH or AUTONOMY_CONF_PATH)
```

## 环境变量

| 环境变量 | 作用 | 未设时的行为 |
|---|---|---|
| `AUTONOMY_PATH` | 发布根 | 退到 `InstalledPrefix()`，再退到编译期目录 |
| `AUTONOMY_CONFIG_DIR` | 显式用户配置根 | 跳过第 2 道，且允许第 4 道生效 |
| `AUTONOMY_CONF_PATH` | 搜索根列表（冒号分隔） | 第 3 道不生效 |
| `--conf` | 直接给文件 | 覆盖前两道 |

`AUTONOMY_CONFIG_DIR` 与 `AUTONOMY_CONF_PATH` 的区别在于目录层级：前者期望
`<dir>/<module>/<file>`，后者期望 `<root>/<module>/conf/<file>`。把两者混用时，最常见的结果是
「目录对了但少了一层 conf」。

## 使用指南

先看日志确认读了哪份：

```text
load conf: /opt/autonomy/share/autonomy/control/conf/controller.pb.txt
```

这行是 `LoadModuleConf` 成功时打的，路径即最终结果。排除法用它最快：把可疑目录改名，重启看
路径是否变化。

要临时覆盖而不改安装树：

```bash
mkdir -p /tmp/myconf/control
cp autonomy/control/conf/controller.pb.txt /tmp/myconf/control/
AUTONOMY_CONFIG_DIR=/tmp/myconf ./autonomy.control --conf=controller.pb.txt
```

要做「绝对确定」的实验，直接用绝对路径，五道闸全部跳过：

```bash
./autonomy.control --conf=/tmp/myconf/control/controller.pb.txt
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 改配置不生效 | 更靠前的文件命中 | 看 `load conf:` 日志 |
| 本地能跑、服务不行 | 传了相对路径，CWD 不同 | 改用绝对路径或设 `AUTONOMY_PATH` |
| 命中旧版本目录 | `AUTONOMY_PATH` 未设 | 显式设置 |
| `conf not found` | 五道闸全未命中 | 按日志里的变量名逐个试 |
| 只找到部分配置 | `AUTONOMY_CONF_PATH` 少一处 conf 层 | 核对目录结构 |
| 用户目录覆盖了现场配置 | 显式设了 `CONFIG_DIR` 却又期望读 `~` | 二者互斥，选一个 |

## 小结

检索分成 5 道闸，顺序是「显式 > 用户 > 搜索 > 用户目录 > 默认」，最后一道闸内部是 3 个根 × 2 种布局。
判定永远是「先命中者生效」，所以排查的唯一起点是 `load conf:` 这行日志；传相对路径时 CWD 会
参与解析，这是「本地能跑、服务不行」的根源。

## 延伸阅读

- 模块服务器如何用这些配置：[模块服务器](05_module_servers.md)
- 插件库路径从哪来：[插件系统](06_plugin_system.md)
- 安装树结构：[安装概览](../02_Installation/01_overview.md)
