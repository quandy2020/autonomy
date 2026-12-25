# 安装故障排查

安装与构建的故障有一个共同特点：**报错位置不等于出错位置**。本页给一套按阶段定位的方法，再给每个
阶段的现象对照表，目标是在三分钟内判断「问题在哪一层」。

## 问题与适用场景

一次完整安装要经过 apt、源码装第三方、configure、编译、链接、运行六个阶段。错误信息只在最后一步
的字面上出现，根因往往在前面的阶段。按层定位比从头重读报错快得多，也更不容易改错地方。

| 你看到的 | 大概率属于 | 先看 |
|---|---|---|
| `Could NOT find …` | 前缀层 | 配置阶段表 |
| `undefined reference` | 链接阶段 | 链接与运行表 |
| `command not found` | 会话层 | 诊断脚本 |
| `loading shared libraries` | 运行期 | 链接与运行表 |
| `cc1plus` 被杀 | 资源 | 编译阶段表 |

## 五条命令定位阶段

![五条命令定位阶段](images/fig_install_triage.png)

五条命令的输出顺序就是阶段顺序：

```bash
cmake --version | head -1                     # 工具链
ls /usr/local/lib/cmake | head -3             # 前缀层
ls build/*/lib | head -3                      # 工程层
echo "$AUTONOMY_BUILD_DIR"; which -a autonomy.planning   # 会话层
ldd "$(which autonomy.planning)" | grep -c "not found"  # 运行期依赖
```

| 输出 | 判断 |
|---|---|
| CMake 低于 3.20 | 工具链阶段，换 CMake（项目脚本装 3.22.1） |
| 前缀目录为空 | 依赖未装，回依赖安装 |
| 工程层无产物 | 构建未成功，看构建日志 |
| `which` 为空或路径不符 | 会话层未注入 |
| `not found` 计数大于零 | 运行期缺库 |

`ldd` 的对象要用一个**真实存在**的可执行文件：`autonomy.planning`、`autonomy.control` 这类域进程。
用 `autolink` 检查的是通信层，看不出各域自己的第三方依赖（PCL、OpenCV、TensorRT）。

## 根因分类

绝大多数故障属于五类之一，先归类再动手：

| 类别 | 特征 | 典型症状 |
|---|---|---|
| 前缀混用 | 两处装了同一库的不同版本 | `Could NOT find` 与链接错误交替出现 |
| 开关不成立 | 下游域开着、上游域关着 | configure 直接 FATAL |
| 环境未注入 | 命令或库找不到 | `command not found`、`loading shared libraries` |
| ABI 冲突 | apt 包与源码装版本混用 | 启动即崩溃、日志静默 |
| 资源不足 | 内存或磁盘 | 编译进程被杀、写盘失败 |

## 依赖阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| apt 报锁被占用 | 另一个包管理器在运行 | 等它结束，不要删锁文件 |
| apt 报依赖破损 | 之前安装被中断 | `sudo apt-get -y --fix-broken install` |
| 第三方脚本中途失败 | 网络、内存或版本 | `--resume-from <脚本名> --skip-installed` 续装 |
| 前缀里出现两套同名库 | 混用了自定义前缀与默认前缀 | 统一前缀，`--force-thirdparty` 重建 |
| 重装后仍然失败 | 缓存了旧的失败产物 | `--clean` 重建，或删前缀下对应目录 |

续装比重装快：脚本按固定顺序执行，从失败那一步继续即可，前面的产物不会重编。

## 配置阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| `Could NOT find Protobuf` | 前缀无 protobuf 或无 `*Config.cmake` | 查前缀 `lib/cmake`，重装依赖 |
| `Could NOT find Ceres` | 缺依赖或安装顺序错 | Ceres 依赖 gflags 与 glog，先装它们 |
| `Could NOT find gRPC` | 未安装 | 装 gRPC，或用 `-DBUILD_GRPC=OFF` 关掉桥接 |
| 提示域依赖 FATAL | 开了下游域却关了上游域 | 按提示补开 `AUTONOMY_BUILD_*` |
| 改开关不生效 | CMake 缓存保存了旧值 | 删该预设构建目录后重新 configure |

最后一类要强调：缓存保存上一次的开关值，改 `CMakeLists.txt` 默认值不会自动生效。判断方法是看
`build/<preset>/CMakeCache.txt` 里的实际值。

## 编译阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| 语法错误指向 `concept`、`std::span` | 编译器不支持 C++20 | 换 GCC 11+ / Clang 14+ |
| `cc1plus` 被 kill | 并行度超过内存 | 降到 `-j2` ~ `-j4` |
| 缺头文件 | 前缀头文件路径缺失 | 确认 `CMAKE_PREFIX_PATH` 指向前缀 |
| 生成代码报版本错 | protoc 与运行库不同源 | 统一前缀，重建 |
| 磁盘写满 | 三个预设各占一份构建目录 | 清理不用的预设 |

## 链接与运行阶段

| 现象 | 原因 | 处理 |
|---|---|---|
| `undefined reference` 指向第三方符号 | 目标没链接该库 | 在 `CMakeLists.txt` 里补依赖，别用全局链接选项 |
| 启动即崩溃且无日志 | glog 版本冲突 | 清 apt 冲突包，重装前缀 |
| `loading shared libraries` | 库路径未注入 | 重新 source，检查 `LD_LIBRARY_PATH` |
| 命令存在但跑的是旧版 | `PATH` 里有多份构建 | `which -a` 确认后清理残留 |
| 容器内缺库 | 运行期依赖没随镜像带入 | `ldd` 对照宿主与容器 |
| 交叉编译产物在板上缺符号 | 工具链 glibc 高于板端 | 换同源 sysroot |

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[apt] --> B[源码装第三方]
  B --> C[configure]
  C -->|失败| Z1[Could NOT find]
  C --> D[编译]
  D -->|失败| Z2[语法/内存]
  D --> E[链接]
  E -->|失败| Z3[undefined reference]
  E --> F[运行]
  F -->|失败| Z4[loading shared libraries]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,D,E,F process
  class Z1,Z2,Z3,Z4 failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--resume-from <脚本>` | str，无 | 从某脚本续装 | 脚本名写错直接失败 |
| `--skip-installed` | flag，关 | 跳过已有产物 | 仍强制重跑 5 个 ABI 关键库 |
| `--force-thirdparty` | flag，关 | 全部重建 | 构建时间显著拉长 |
| `--no-purge-conflicts` | flag，关 | 不清理 apt 冲突包 | 极易出现双 glog |
| `CMAKE_BUILD_TYPE` | CMake STRING，未设时强制 Release | 优化级别 | 空类型时优化为 0 |

## 使用指南

把判断固化成一段脚本，出问题先跑它，把输出贴进问题单：

```bash
{
  echo "== toolchain"; cmake --version | head -1; g++ -dumpversion
  echo "== prefix"; ls /usr/local/lib/cmake 2>/dev/null | head -5
  echo "== build"; ls build/*/lib 2>/dev/null | head -5
  echo "== session"; echo "$AUTONOMY_BUILD_DIR"; which -a autonomy.planning
  echo "== runtime"; ldd "$(which autonomy.planning 2>/dev/null)" 2>/dev/null | grep "not found" | head
} > /tmp/autonomy-diag.txt
cat /tmp/autonomy-diag.txt
```

## 失败模式

| 现象 | 层 | 处理 |
|---|---|---|
| 装完两条依赖都「找不到」 | 前缀层 | 检查是否混用了 `~/.local` |
| configure 通过但编不过 | 工程层 | 看首个编译错误，不要看最后的链接错误 |
| 同一命令两个版本 | 会话层 | `which -a` 后清理 `PATH` |
| 容器里正常、宿主异常 | 会话层 | 两套环境变量不同，逐项对比 |
| 板端 `not found` | 运行期 | 用 `ldd` 在板上复核，补库或改 RPATH |

## 小结

排查的关键不是背错误信息，而是先确定层：工具链、前缀、工程、会话、运行期。五条命令给出分层结论，
后面每张表只在对应层内使用。最省时间的三个判断是：CMake 版本是否 ≥ 3.20、前缀 `lib/cmake` 是否非空、
`ldd` 是否报 `not found`。

## 延伸阅读

- 四层与两次注入：[安装总体模型](01_overview.md)
- 依赖三层与 purge 清单：[依赖安装](04_dependencies.md)
- 开关语义与预设：[编译与模块化](06_build.md)
- 板端专项：[嵌入式板端](09_embedded_board.md)
