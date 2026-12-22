# 共享组件清单

`autonomy/common/` 下有 16 个子目录、三百多个源文件。它们被编进同一个 `autonomy_common`，看起来是一个
整体，实际上只有八个真的在链路里。这一页把「谁被谁用」列成一张表，供两种场合使用：改代码前确认改动半径，
裁剪时确认哪些可以整目录拿掉。

![16 个目录的外部引用数：8 个在用、2 个只在内部、1 个间接在用、5 个零引用](images/fig_common_inventory.png)

横条越长，说明改它的影响面越大。`math` 与 `observation` 是两根长条——前者被控制、定位、规划同时引用，
后者是 FAR 与 TARE 的数据入口。第三根是 `transform`：它只被定位引用，但 argus 有 26 个文件用到它。
右下角那一格是这份清点最容易错的地方：同一个目录有两种 include 写法。

## 统计口径

这一页的数字来自对全仓的一次扫描，口径必须说清，否则无法复核：

| 项 | 定义 |
|---|---|
| 源文件 | 该目录下 `*.hpp`、`*.h`、`*.cpp`、`*.cc` 的数量 |
| 外部引用 | 含有 `#include "autonomy/common/<目录>/…"` **或** `#include "common/<目录>/…"` 的文件数，**排除该目录自身** |
| 内部引用 | 引用方仍在 `autonomy/common/` 之内 |

用「被 include 的文件数」而不是「被调用次数」，是因为前者能直接从源码核对，不依赖运行时行为。

第二种写法必须一起算：argus 是从上游整体移植的，它的 include 写成相对路径 `"common/transform/…"`，
靠 include 目录解析到 `autonomy/common/`。只按带前缀的写法统计，会把 `transform` 误判成零引用、
把 `math` 从 65 少算到 38。

## 统计口径的数学表达

把「外部引用」写成一个集合式，才好复核。设 $F$ 为全仓源文件集合，$D_d$ 为目录 $d$ 下的文件集合，
$\mathrm{Inc}(f)$ 为文件 $f$ 的全部 include 路径，$\pi$ 为把 include 路径归一到 `autonomy/` 根之后的映射：

$$
\mathrm{Ext}(d)=\Bigl|\bigl\{\,f\in F\setminus D_d\;:\;\exists p\in\mathrm{Inc}(f),\ \pi(p)\in\mathrm{autonomy/common}/d/\,\bigr\}\Bigr|
$$

$\pi$ 是这一步的关键：它把 `"common/math/se3.hpp"` 与 `"autonomy/common/math/se3.hpp"` 映到同一条路径。
argus 的 26 处引用全部写的是前者，漏掉 $\pi$ 就会把 `transform` 算成 0。

「间接引用」是另一种关系，不能并进同一个集合式：

$$
\mathrm{Ind}(d)=\Bigl|\bigl\{\,f\in F\setminus D_d\;:\;\exists p\in\mathrm{Inc}(f),\ \pi(p)\ \text{经 include 目录解析到}\ d\,\bigr\}\Bigr|
$$

`yaml_cpp_shim` 的 $\mathrm{Ext}$ 是 0、$\mathrm{Ind}$ 是 18：没有文件直接写它的路径，但 18 个文件的
`<yaml-cpp/yaml.h>` 会被解析到它。两类引用要分开报，否则「按名字搜不到就该删」的推论会出错。

## 全景

| 目录 | 源文件 | 外部引用 | 谁在用 |
|---|---|---|---|
| `math` | 121 | 65 | 定位 41、控制 13、规划 8、地图 1、语音 1、automanip 1，另 `common` 内部 2 |
| `observation` | 28 | 35 | 规划 22、任务 10、控制 3 |
| `transform` | 5 | 26 | 定位 26（argus 的相对 include） |
| `network` | 51 | 19 | 控制 10、感知 9 |
| `navigation` | 19 | 14 | 规划 12、控制 1、任务 1 |
| `async_grpc` | 34 | 5 | 只有 `bridge` |
| `helper_functions` | 11 | 3 | `bridge` 3，其余在 `common` 内部 |
| `kalman_filter` | 4 | 1 | 平面 EKF；另有 `math/steering` 的曲率协方差 |
| `state_vector` | 7 | 0 | 仅 `common` 内部（13 处） |
| `motion_model` | 9 | 0 | 仅被 `state_estimation` 使用（内部 2 处） |
| `yaml_cpp_shim` | 2 | 0（间接 18） | 被 `<yaml-cpp/yaml.h>` 解析到，见「间接在用」 |
| `state_estimation` | 13 | 0 | 无 |
| `eventpp` | 24 | 0 | 无 |
| `optimization` | 18 | 0 | 无 |
| `signal_processing` | 6 | 0 | 无 |
| `signal_filters` | 4 | 0 | 无 |

## 四档与处理方式

### 外部在用（八）

改这些要跑对应域的回归，删除会直接断链。其中三根长条值得单独记住：

| 目录 | 为什么影响面大 |
|---|---|
| `math` | 样条、转向、SE(3)、几何被三个域共用，改一处签名会连带编译失败 |
| `observation` | FAR 与 TARE 都从它取只读视图，改字段等于改两个规划器的输入契约 |
| `transform` | argus 的位姿、关键帧、因子图都建在它上面，26 个文件直接 include |

`async_grpc` 只被 `bridge` 用，`kalman_filter` 只被平面 EKF 与曲率协方差用——这两个虽然「在用」，但半径
很小，改动可以只验一处。`transform` 相反：引用数排第三，却只集中在定位一个域，所以回归范围是「argus
全量」而不是「全仓」。

### 仅在 common 内部（二）

`state_vector`（内部 13 处）与 `motion_model`（内部 2 处）的外部引用为 0，只有 `common` 自己用。关系是：
`state_estimation` 用到这两者，而 `state_estimation` 自己零外部引用。整组在运行期都不产生任何效果，
只在单测里被验证——`Prediction` 章里那句「运动模型可直接用、流水线还没接」说的就是这一组的状态。

### 间接在用（一）

`yaml_cpp_shim` 按 include 路径统计是 0：没有任何文件写 `#include "common/yaml_cpp_shim/…"`。它靠的是
**include 目录重定向**——`yaml_cpp_shim/yaml-cpp/yaml.h` 只有一行 `#include "autonomy/common/yaml.hpp"`，
而 `common/CMakeLists.txt` 把这个目录加进 `BUILD_INTERFACE`。于是任何写 `<yaml-cpp/yaml.h>` 的代码，
拿到的都是 fkYAML 支撑的兼容实现。全仓这样的文件有 18 个：地图 10、autoviz 3、音频 1、定位 1、
任务 1、公共 1、autodriver 1。

**它不能当零引用裁掉。** 删掉这个目录，这 18 个文件会立刻找不到 `<yaml-cpp/yaml.h>`；要真去掉它，
得先把这些 include 逐个改成 `autonomy/common/yaml.hpp`。

### 零引用（五）

| 目录 | 内容 | 备注 |
|---|---|---|
| `eventpp` | header-only 事件分发器（callbacklist、eventdispatcher、eventqueue 等） | 全仓无任何 include，含 thirdparty 与 autolink |
| `optimization` | ifopt 风格通用优化接口 + Ipopt 适配 | `ipopt/` 只在找到 Ipopt 时才编译 |
| `state_estimation` | CRTP 卡尔曼滤波 + 噪声模型 + 观测模型 | 只被自己的测试使用 |
| `signal_processing` | Butterworth、一维低通 | 无引用 |
| `signal_filters` | 滤波工厂与低通基类 | 无引用 |

三个「transform」要分清：`autonomy/transform/` 是**域**（TF 树、`transform::tf2::getYaw`），被规划与
定位广泛引用；`autonomy/common/transform/` 是**工具**（`rigid_transform`、`transform` 两个类），被 argus
的 26 个文件引用；`argus/common/rigid_transform.hpp` 是移植时带进来的**私有副本**，另有 13 个文件用它。
三者同名不同物，见[坐标变换（transform 域）](09_transform.md)。

## 为什么会有零引用

两类原因，都不是「忘了删」：

| 目录 | 成因 | 证据 |
|---|---|---|
| `optimization` | 通用优化接口没人接：Atlas 用的是自己的 `atlas/common/optimization/`（g2o 封装） | 全仓 0 处 include |
| `signal_filters`、`signal_processing` | 从上游一并搬来的滤波通用件，本仓库的滤波都在控制与地图里各自实现 | 全仓 0 处 include |
| `state_estimation` | CRTP 卡尔曼滤波只有自己的单测在用；真正跑的是 `localization/fusion/planar_ekf` | 外部 0、内部 0 |
| `eventpp` | header-only 事件库，随附的第三方件都没有 include 它 | 全仓 0 处 include |

把上游的优化层换成仓库通用版，要连它的地图表示、稀疏结构与数值回归一起改，收益远小于风险；这也是
`optimization` 一直没人接的原因。求解器那一层的完整分布见[优化器地图](13_solver_landscape.md)。

`transform` 是相反的例子：它**在用**，但同一件事有两份实现并存——argus 的 13 个文件用私有副本，
26 个文件用 `common/transform`。改私有副本只影响前者，改通用版只影响后者。

## 使用指南

改任何 `common/` 下的代码前，先查这张表回答两个问题：

1. 它属于哪一档？外部在用就要跑对应域回归；零引用只跑它自己的单测即可。
2. 有没有同名目录？`optimization` 与 `transform` 都至少有两个同名副本，先确认打开的是哪一个。

裁剪时，五个零引用目录可以整目录排除。做之前确认两点：CMake 是否用 `GLOB_RECURSE` 收了它们（收了就要
加 `EXCLUDE REGEX`），以及是否有 `thirdparty` 间接包含（`eventpp` 已确认没有）。

`yaml_cpp_shim` 看上去也是 0，但它不能裁：全仓有 18 个源文件写 `<yaml-cpp/yaml.h>`，都靠它解析。
这条是这份清单最容易踩的坑——「按目录名搜不到」不等于「没人用」。

调 `math` 时优先跑它自己的测试组：`math/` 下有 19 个 `*_test.cpp`，覆盖贝塞尔与样条等价性、转向几何、
SE(3) 往返与多项式求根，比直接跑全栈快得多。

裁剪时改的是这一处（`autonomy/common/CMakeLists.txt`）：

```cmake
file(GLOB_RECURSE AUTONOMY_COMMON_SRCS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "main\.cpp$")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "_test\.cpp$")
if(NOT Ipopt_FOUND)
  list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/optimization/ipopt/")
endif()
```

验证只跑一个域：`ctest --test-dir build/autonomy --output-on-failure -R '^autonomy\.common\.'`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 改了 `common/optimization` 行为没变 | 它零引用，改的不是在跑的那一份 | 查[优化器地图](13_solver_landscape.md)找到真实实现 |
| 改了 `common/transform` 行为没变 | argus 那 13 处用的是 `argus/common/rigid_transform.hpp` 私有副本 | 改对应副本，或统一到通用版 |
| 加了 `eventpp` 的用法却链接不到 | 它是 header-only，不需要链接 | 加 include 目录，而不是链接库 |
| 裁剪后某个域编译失败 | 该目录虽无外部引用，却被同域内部使用 | 先看内部引用那一列 |
| 链接报 Ipopt 符号缺失 | 本机未找到 Ipopt，`optimization/ipopt/` 未参与编译 | 装 Ipopt 或不用这套接口 |

## 小结

16 个目录里，8 个被 `common` 之外的代码引用，2 个只在内部闭环，1 个靠 include 重定向间接在用，
5 个零引用。长条是 `math`（65）、`observation`（35）与 `transform`（26），分别对应算法底座、
规划的数据入口与定位的几何基础。零引用不是遗漏，而是移植时通用件没人接；反过来，`transform` 与
`yaml_cpp_shim` 提醒另一件事——「搜不到引用」有两种可能，一种是真没人用，另一种是引用写在别处。

## 延伸阅读

- 数学库内部的取舍：[共享数学与估计库](10_shared_math.md)
- 优化层分布在谁手里：[优化器地图](13_solver_landscape.md)
- 观测契约与损失记账：[观测契约：只读视图与损失记账](11_observation_contract.md)
- 几何安全的调用方：[几何安全与目标适配](12_geometry_safety.md)

接下来读：[系统域：监控、安全与 OTA](15_system_domain.md)。
