# 安装故障排查

报错位置不等于出错位置。安装要过 apt、源码装第三方、configure、编译、链接、运行六个阶段，
错误只出现在最后一步的字面上，根因常在前面的阶段。

## 定位阶段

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

`ldd` 的对象要用真实存在的域进程，如 `autonomy.planning`、`autonomy.control`。查 `autolink`
看不到各域自己的第三方依赖（PCL、OpenCV、TensorRT）。

提问题单时贴这段输出，比贴报错原文有用：

```bash
{
  echo "== toolchain"; cmake --version | head -1; g++ -dumpversion
  echo "== prefix"; ls /usr/local/lib/cmake 2>/dev/null | head -5
  echo "== build"; ls build/*/lib 2>/dev/null | head -5
  echo "== session"; echo "$AUTONOMY_BUILD_DIR"; which -a autonomy.planning
  echo "== runtime"; ldd "$(which autonomy.planning 2>/dev/null)" 2>/dev/null | grep "not found"
} > /tmp/autonomy-diag.txt
```

## 五类根因

绝大多数故障落在这五类里，先归类再动手：

| 类别 | 特征 | 典型症状 |
|---|---|---|
| 前缀混用 | 两处装了同一库的不同版本 | `Could NOT find` 与链接错误交替出现 |
| 开关不成立 | 下游域开着、上游域关着 | configure 直接 FATAL |
| 环境未注入 | 命令或库找不到 | `command not found`、`loading shared libraries` |
| ABI 冲突 | apt 包与源码装版本混用 | 启动即崩溃、日志静默 |
| 资源不足 | 内存或磁盘 | 编译进程被杀、写盘失败 |

## 依赖与配置

### 依赖装不上

| 现象 | 处理 |
|---|---|
| apt 报锁被占用 | 等另一个包管理器结束，不要删锁文件 |
| apt 报依赖破损（上次安装被中断） | `sudo apt-get -y --fix-broken install` |
| 第三方脚本中途失败 | `--resume-from <脚本名> --skip-installed` 续装，不必重来 |
| 前缀里出现两套同名库 | 混用了自定义前缀与默认前缀，统一前缀后 `--force-thirdparty` 重建 |
| 重装后仍然失败 | 缓存了旧的失败产物，加 `--clean` 重建，或删前缀下对应目录 |

续装比重装快：脚本按固定顺序走，从失败那一步继续，前面的产物不会重编。

### configure 找不到

| 现象 | 处理 |
|---|---|
| `Could NOT find Protobuf` | 前缀无 protobuf 或缺 `*Config.cmake`，查前缀 `lib/cmake` 后重装依赖 |
| `Could NOT find Ceres` | Ceres 依赖 gflags 与 glog，按序先装这两个 |
| `Could NOT find gRPC` | 装 gRPC，或用 `-DBUILD_GRPC=OFF` 关掉桥接 |
| 提示域依赖 FATAL | 开了下游域却关了上游域，按提示补开 `AUTONOMY_BUILD_*` |
| 改开关不生效 | 缓存存着旧值，删该预设构建目录后重新 configure |

判断开关实际值看 `build/<preset>/CMakeCache.txt`，不要看 `CMakeLists.txt` 的默认值。

## 编译与链接

### 编译

| 现象 | 处理 |
|---|---|
| 语法错误指向 `concept`、`std::span` | 编译器不支持 C++20，换 GCC 11+ / Clang 14+ |
| `cc1plus` 被 kill | 并行度超过内存，降到 `-j2` 到 `-j4` |
| 缺头文件 | 确认 `CMAKE_PREFIX_PATH` 指向前缀 |
| 生成代码报版本错 | protoc 与运行库不同源，统一前缀后重建 |
| 磁盘写满 | 三个预设各占一份构建目录，清理不用的预设 |

### 链接与运行

| 现象 | 处理 |
|---|---|
| `undefined reference` 指向第三方符号 | 在 `CMakeLists.txt` 里补依赖，别用全局链接选项 |
| 启动即崩溃且无日志 | glog 版本冲突，清 apt 冲突包后重装前缀 |
| `loading shared libraries` | 库路径未注入，重新 source 并检查 `LD_LIBRARY_PATH` |
| 命令存在但跑的是旧版 | `PATH` 里有多份构建，`which -a` 确认后清残留 |
| 容器内缺库 | 运行期依赖没随镜像带入，`ldd` 对照宿主与容器 |
| 交叉编译产物在板上缺符号 | 工具链 glibc 高于板端，换同源 sysroot |

同一命令出现两个版本、容器正常而宿主异常，都属于会话层：两套环境变量不同，逐项对比即可。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--resume-from <脚本>` | str，无 | 从某脚本续装 | 脚本名写错直接失败 |
| `--skip-installed` | flag，关 | 跳过已有产物 | 仍强制重跑 5 个 ABI 关键库 |
| `--force-thirdparty` | flag，关 | 全部重建 | 构建时间显著拉长 |
| `--no-purge-conflicts` | flag，关 | 不清理 apt 冲突包 | 极易出现双 glog |
| `CMAKE_BUILD_TYPE` | CMake STRING，未设时强制 Release | 优化级别 | 空类型时优化为 0 |
