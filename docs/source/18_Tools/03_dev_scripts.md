# 开发脚本

`scripts/` 顶层有 12 个脚本与一份 `README.md`，另分 `cmake/`、`install_deps/`、`nfs_boards/`、
`tests/`、`training/` 五个子目录。下面按用途分四组讲前九个，最后单列另外三个构建与联调脚本。
本页给的是每个脚本真实的命令行与常用参数，不是示意。

![四组脚本与各自的入口](images/fig_dev_scripts.png)

左边三组是「让机器能跑起来」的先后顺序，最右一组在跑完之后用。看这张图时注意每张卡里的文件名：
文档与命令行里的脚本名要和它们逐字一致，`install_deps`（目录）与 `install_dependencies.py`（脚本）
是两个东西。

## 安装：`install_dependencies.py`

唯一入口，把 apt 依赖与第三方源码安装串起来。参数：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--profile` | choices `full`/`board`，按主机推断 | `full` 含 Ogre 与 Assimp（桌面与 CI）；`board` 是 headless aarch64 | 在 aarch64 上误用 `full` 会装不上的图形依赖 |
| `--list` | flag | 只打印该 profile 的 apt 包与第三方脚本清单，然后退出 | 无副作用 |
| `--dry-run` | flag | 打印将执行的命令，不执行 | 无副作用 |
| `--apt-only` | flag | 只装 apt 依赖 | 与 `--thirdparty-only` 同时给时行为未定义 |
| `--thirdparty-only` | flag | 只跑 `docker/install/*.sh` | 同上 |
| `--skip-installed` | flag | 前缀下已存在产物时跳过对应脚本 | 前缀指错时会全部重装 |
| `--force-thirdparty` | flag | 忽略 `--skip-installed`，全部重建 | 耗时显著变长 |
| `--resume-from` | str，None | 从指定第三方脚本接着装，例如 `install_ceres_solver.sh` | 脚本名写错时直接报错退出 |
| `--prefix` | str，`/usr/local` | 第三方统一安装前缀，导出为 `AUTONOMY_INSTALL_PREFIX` | 与 CMake 的 `CMAKE_PREFIX_PATH` 不一致时找不到库 |
| `--no-purge-conflicts` | flag | 不 purge 系统 glog / gflags / ceres / protobuf / grpc | 保留系统包后可能与自建版本冲突 |

`--profile` 的缺省值不是写死的：`default_profile` 按主机架构推断，aarch64 板卡上默认就是 `board`。

两个参数最容易踩坑：

- `--prefix` 不能与 `~/.local` 混用。脚本会以该前缀导出 `AUTONOMY_INSTALL_PREFIX`，混用后
  CMake 与运行时会各找一半，表现为「编译过、运行时找不到库」。
- `--resume-from` 只接受合法脚本名，传错会直接列出可选值后退出，不会静默从头开始。

审阅别人机器上的安装计划时，先跑这两个：

```bash
python3 scripts/install_dependencies.py --profile board --list
python3 scripts/install_dependencies.py --profile board --dry-run
```

## 环境：`setup_environment.bash`

每个终端 source 一次。它按「install 布局 / source 布局」自动判断，不需要手工改路径：

| 变量 | 含义 |
|---|---|
| `AUTONOMY_ROOT` / `AUTONOMY_PREFIX` | 仓库根或安装前缀 |
| `AUTONOMY_SETUP_LAYOUT` | `install` 或 `source` |
| `AUTONOMY_BUILD_DIR` | 构建目录，缺省 `${AUTONOMY_ROOT}/build` |
| `AUTONOMY_CONFIG_DIR` | 缺省 `~/.autonomy/config` |
| `AUTONOMY_CONF_PATH` | 配置搜索路径 |
| `AUTONOMY_BT_PLUGIN_PATH` | 行为树节点库路径 |
| `AUTONOMY_BRIDGE_TARGET` | 缺省 `127.0.0.1:5005` |
| `AUTOLINK_PATH` / `AUTOLINK_BUILD_DIR` | autolink 的安装或源码位置 |

路径注入是幂等的：重复 source 不会让 `PATH` 越来越长，脚本会先 scrub 掉自己上一次加进去的段
（`_AUTONOMY_PATH_SCRUB`）。这一点对反复开关终端的人很重要。

日志开关也在这里设，不在命令行：

```bash
GLOG_v=3 GLOG_logtostderr=1 autolink launch start task.launch
```

## 验证：四个 `validate_*`

| 脚本 | 必填参数 | 验证什么 |
|---|---|---|
| `validate_autosim_environment.py` | `--config`、`--output` | 仿真配置能否加载、跑 `--steps`（默认 250）步 |
| `validate_native_applications.py` | `--manifest`、`--report` | 原生应用能否启动（`--host`、`--container`、`--jobs` 默认 4） |
| `validate_native_exploration.py` | 见脚本 help | 探索链路端到端 |
| `validate_rgbd_localization.py` | 见脚本 help | RGB-D 定位 |

前两个在 CI 与本地都能跑；后两个需要真实数据或容器环境。它们的输出都是文件（`--output` /
`--report`），便于留档比对，而不是只看终端里有没有红字。

## 数据：三个换算脚本

| 脚本 | 必填参数 | 做什么 |
|---|---|---|
| `compare_exploration_maps.py` | `--ground-truth`、`--algorithm-map`、`--start-pose`、`--robot-radius` | 两份栅格按同一口径比对 |
| `project_exploration_grid.py` | `--source-map`、`--target-grid`、`--transform`、`--output` | 把一份地图投影到另一份的网格上 |
| `export_defm_depth_features.py` | 见脚本 help | 提取深度特征 |

`compare_exploration_maps.py` 的两个阈值决定「什么算占用」：`0 ≤ 值 ≤ --free-max`（默认 20）
算自由，`≥ --occupied-min`（默认 65）算障碍，负值（未知）两边都不算。脚本会校验
`0 ≤ free_max < occupied_min ≤ 100`，不满足直接抛错。两个阈值会写进输出 JSON 的 `thresholds`
字段，比对两份报告前先确认这一项相同。

`project_exploration_grid.py` 的 `--aggregation` 有两种聚合方式，语义不是「取平均」而是两种保守：
`maximum`（缺省）取最大占用值，保持障碍优先级；`minimum` 取最弱的测量质量，用于保守地评估
地图质量。两种模式都不会在未知源区域「发明」证据——反投影框里只要有一个源格未知，目标格就
判为未知。

## 构建与联调：另外三个脚本

图上 `build_autonomy_autocmake.sh` 归在「环境」、`sync_native_exploration.py` 归在「数据」，
`share_nfs_workspace.sh` 没有画上；三个都不进前四组的主线参数表，统一放在这里。它们的共同点是
只服务构建与联调，不改变运行期行为：

| 脚本 | 用途 | 典型调用 |
|---|---|---|
| `build_autonomy_autocmake.sh` | 走 autocmake 构建：`full` / `select <pkg…>` / `up-to <pkg>` / 单包 | `scripts/build_autonomy_autocmake.sh select automsgs autolink autonomy` |
| `share_nfs_workspace.sh` | x86 主机导出工作区、Firefly 挂载；`all` / `status` / `down`，也可拆成 `server` 与 `client` | `bash scripts/share_nfs_workspace.sh status` |
| `sync_native_exploration.py` | 按显式清单同步原生源码，逐项做摘要校验、备份与原子替换 | `python3 scripts/sync_native_exploration.py --help` |

第一条的额外 CMake 参数要放在 `--` 之后，例如 `... full -- -DBUILD_AUTOVIZ=OFF`；不加分隔符时会被当成
模式名或包名。构建目录与安装目录分别由 `AUTONOMY_BUILD_BASE`、`AUTONOMY_INSTALL_BASE` 覆盖，缺省是
仓库根下的 `build/` 与 `install/`。

第三条与普通 `rsync` 的区别在于：它从不把目录展开成隐式写入集合，只按清单里列出的文件逐个校验
「远端当前摘要是否等于预期」；任何一项不符就停下，不会把本地版本覆盖上去。原生探索那一章的
「同步边界」讲的就是这条约束。

## 使用指南

| 场景 | 做法 |
|---|---|
| 新机器首次装 | `--profile` 选对，先 `--list` 再执行 |
| 装到一半中断 | `--resume-from <失败的那个脚本>` |
| 改动后回归 | 先跑 `validate_native_applications.py`，再跑数据类脚本 |
| 比对两份地图 | 固定 `--free-max` 与 `--occupied-min` |

```bash
# 先看这个 profile 会装什么
python3 scripts/install_dependencies.py --profile full --list
# 正式安装；已装好的第三方可跳过
python3 scripts/install_dependencies.py --profile full --skip-installed
# 中途失败从指定脚本续跑
python3 scripts/install_dependencies.py --resume-from install_ceres_solver.sh
# 回归
python3 scripts/validate_native_applications.py
```

## 失效条件

| 条件 | 现象 |
|---|---|
| `--prefix` 与 `~/.local` 混用 | 编译通过，运行时报找不到库 |
| 用 `board` profile 装桌面环境 | 缺 Ogre / Assimp，autoviz 起不来 |
| `--resume-from` 传了目录名 | 立即报错并列出合法值 |
| 比对时阈值不同 | 两份报告的占用率不可比 |

## 小结

四组脚本各管一段：`install_dependencies.py` 装、`setup_environment.bash` 配、`validate_*` 验、
三个数据脚本换算。参数里最需要记的是 `--profile`、`--prefix` 与比对阈值——它们错了不会报错，
只会让结果不可用。

## 延伸阅读

- 安装细节： [安装章节](../02_Installation/00_guide.md)
- 工具总览：[工具概览](01_overview.md)
- 数据基准：[板端资源基线](../04_Running/09_board_task_launch_benchmark.md)

接下来读：[录制与回放](04_rosbag.md)。
