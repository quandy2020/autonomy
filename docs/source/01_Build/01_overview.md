# 安装总体模型

报错位置不等于出错位置：`Could NOT find Protobuf` 出在 configure，缺的却是前缀层；
`loading shared libraries` 出在启动，缺的是会话层。按层归类，才能一次改对地方。

## 四层

![安装的四层与两次注入](images/fig_install_layers.png)

| 层 | 内容 | 出错症状 |
|---|---|---|
| 系统层 | apt：编译器、CMake 3.22.1、Ninja、基础库 | 编译器缺失、`ninja` 不在 `PATH` |
| 前缀层 | `/usr/local`：protobuf、gRPC、glog、gflags、Ceres、BehaviorTree.CPP | `Could NOT find …` |
| 工程层 | `build/<preset>/lib`、`bin`：库、可执行文件与生成的 proto | `loading shared libraries` |
| 会话层 | 当前 shell 的 `PATH`、`LD_LIBRARY_PATH`、`AUTONOMY_*` | 新开终端失效、指向旧构建 |

层与层之间只有「查找路径」一种关系：系统层走默认路径，前缀层靠 `CMAKE_PREFIX_PATH` 与
`*Config.cmake`，工程层走 `PATH` 与 `LD_LIBRARY_PATH`，会话层就是当前 shell 的这几个变量。
跨层直连（例如把源码目录塞进 `LD_LIBRARY_PATH`）会制造不可回滚的混合状态。

## 单一前缀

protobuf、gRPC、glog、gflags、Ceres、BehaviorTree.CPP 必须装进同一个前缀（默认 `/usr/local`）：

| 理由 | 机制 | 违反后 |
|---|---|---|
| ABI 一致 | 同一库的 apt 版与源码版符号布局可能不同 | 桌面链接成功、目标机运行失败 |
| 查找顺序可预测 | `find_package` 先看 `CMAKE_PREFIX_PATH`，再看系统路径 | 选哪个版本取决于调用方，不取决于意图 |
| 可回滚 | 单一前缀能整体打包、替换、删除 | 散落两处时只能重装 |

依赖脚本据此先清掉与源码装冲突的 apt 包（glog、gflags、ceres、protobuf、gRPC 的开发包），
再从前缀编译。`--no-purge-conflicts` 可跳过清理，但等于放弃上面三条。

## 两次注入与产物

「注入」指把某一层的路径告诉会话，整个过程只有两次：

| 注入 | 时机 | 载体 | 失败后果 |
|---|---|---|---|
| 前缀注入 | 依赖装完之后 | preset 的 `CMAKE_PREFIX_PATH`，或手工 `-D` | CMake 找不到第三方 |
| 产物注入 | 构建完成之后 | `scripts/setup_environment.bash` 或安装树的 `setup.bash` | 命令与库找不到 |

产物按固定约定落位：

| 产物 | 位置 |
|---|---|
| 库 | `build/<preset>/lib`，`autonomy_<domain>` 与别名 `autonomy::<domain>` |
| 可执行文件 | `build/<preset>/bin`，`autonomy.<domain>` |
| 生成的 proto 代码 | 构建树内，由 `autonomy_add_proto()` 汇总成 `autonomy_proto` |
| 安装树 | `<prefix>/share/autonomy/<域>/conf`，配置随包安装 |

产物注入是幂等的：已存在的目录不会重复前置，重复 `source` 不会让 `PATH` 越写越长。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `CMAKE_PREFIX_PATH` | CMake 变量（分号分隔路径），空 | 前缀层查找入口 | 找不到 protobuf/gRPC |
| `CMAKE_BUILD_TYPE` | CMake STRING，未设时强制 `Release` | 优化级别 | 空类型时优化为 0，编译与运行都慢 |
| `AUTONOMY_INSTALL_PREFIX` | 环境变量（路径），自动推断 | 安装前缀 | 与 `~/.local` 混用时出现两套依赖 |
| `BUILD_<FEATURE>` | CMake BOOL option，见构建章节 | 是否编周边 | 关掉 `BUILD_GRPC` 就没有 `autonomy.bridge` |

## 按层自检

四条命令覆盖四层，都有输出才算齐全：

```bash
cmake --version | head -1                 # 系统层
ls /usr/local/lib/cmake | head -3         # 前缀层
ls build/release/lib | head -3            # 工程层
which -a autonomy.planning                # 会话层
```

某条空行就是那一层没装好，先补那一层再往下看。四条都过之后的问题属于运行期，
见[运行指南](../02_Run/00_guide.md)。

| 现象 | 层 | 处理 |
|---|---|---|
| `Could NOT find Ceres` | 前缀层 | 检查安装顺序：Ceres 依赖 gflags 与 glog |
| 前缀里出现两套同名库 | 前缀层 | 统一前缀，`--force-thirdparty` 重建 |
| 产物在但命令找不到 | 会话层 | 重新 source 环境脚本 |
| `loading shared libraries` | 工程层 / 会话层 | 检查 `LD_LIBRARY_PATH` 与安装前缀 |
| 桌面能编、板端跑不起来 | 前缀层（ABI） | 用与板端同源的 sysroot 交叉编译 |
