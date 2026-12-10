# 仓库与生态

本章解决「东西在哪、开关叫什么、产物在哪、怎么加东西」四个问题。前面几章讲系统，
这一章讲这棵树本身。

## 顶层目录

```text
autonomy/
├── autonomy/            核心业务域（15 个 domain）
├── automsgs/            protobuf 消息与 RPC
├── autolink/            IPC 运行时与命令行
├── autoviz/             可视化
├── autosim/             仿真
├── automanip/           机械臂与足式参考实现
├── autodriver/          底盘与传感器驱动
├── autoloop/            数据闭环
├── ansible/             部署编排
├── autocmake/           CMake 打包导出
├── cmake/               构建模块（域图、依赖、导出）
├── docker/              x86 与 ARM 镜像
├── scripts/             安装、校验、训练脚本
├── tools/               仓库级工具
├── benchmark/           性能基准
├── docs/                Sphinx 文档（本章所在）
├── CMakeLists.txt       顶层构建
├── CMakePresets.json    三个构建 preset
└── autonomy.sh          统一命令行
```

读代码的顺序建议：`autonomy/common` → `automsgs/proto` → `autolink` → 你负责的域。
理由：前三个定义了「公共工具、数据结构、传输方式」，跳过它们直接读算法，会遇到
大量不认识的类型。

## 业务域清单

`autonomy/` 下每个目录是一个域，可独立编译：

| 域 | 交付物 | 依赖的关键域 |
|---|---|---|
| `common` | `libautonomy.common` | 无（基础库） |
| `transform` | `libautonomy.transform` | common |
| `vehicle` | `libautonomy.vehicle` | common、transform |
| `map` | `libautonomy.map` + `autonomy.map` | common、transform |
| `localization` | `libautonomy.localization` + `autonomy.localization` | map、transform |
| `perception` | 库 + 进程 | common |
| `planning` | 库 + `autonomy.planning` | map、common |
| `control` | 库 + `autonomy.control` | vehicle、common |
| `prediction` | 库 | perception |
| `task` | 库 + `autonomy.task` | planning、control |
| `system` | 库 + 编排与监控 | 全部门 |
| `bridge` | 库 + `autonomy.bridge` | automsgs、gRPC |
| `audio` | 库 + `autonomy.audio` | common |
| `sensor` | 库 | autodriver |
| `tools` | 头文件与辅助 | common |

依赖只允许向上（后列依赖前列），跨层依赖要在 `CMakeLists.txt` 里显式声明，代码里
不允许「顺手 include」。

## 编译开关

两类开关，语义不同：

| 开关 | 作用 | 默认 |
|---|---|---|
| `BUILD_GRPC` | 编译 gRPC 与桥接进程 | ON |
| `BUILD_PROMETHEUS` | 指标上报 | OFF |
| `BUILD_TEST` | 单元测试 | OFF |
| `BUILD_TOOLS` | 工具目标 | ON |
| `BUILD_AUTOVIZ` | 可视化 | ON |
| `BUILD_DOCS` | Sphinx 文档 | OFF |
| `AUTONOMY_BUILD_<DOMAIN>` | 单个业务域 | 依 preset |

`BUILD_*` 控制「周边能力」，`AUTONOMY_BUILD_*` 控制「业务域」。裁剪上车镜像时只动
后者，前者保持默认，避免把工具链一起裁掉。

三个 preset 的定位：

| preset | 开关取向 | 场景 |
|---|---|---|
| `autonomy-minimal` | 只开 common、transform、vehicle、map | 验证工具链 |
| `release` | 核心域全开，关测试与可视化 | 量产镜像 |
| `jdr-board` | 板端裁剪 | 嵌入式 |

## 构建产物

| 产物 | 位置 | 说明 |
|---|---|---|
| 静态/动态库 | `build/lib` | `libautonomy.<domain>.so` |
| 可执行文件 | `build/bin` | `autonomy.<domain>` |
| 生成的头文件 | `build/gen` | protobuf 生成物 |
| 安装前缀 | `install/` | `lib`、`bin`、`share/autonomy` |
| 环境脚本 | `install/share/autonomy/setup.bash` | 安装后 source |

`build/bin` 必须进 `PATH`，否则 `autolink_launch` 找不到域进程。这一点在
[02 快速上手](02_quickstart.md) 里已经踩过一次。

## 配置加载

配置按三层覆盖，后加载者优先：

```text
1  代码内默认值          proto 字段默认
2  包默认配置            autonomy/<domain>/conf/*.pb.txt
3  用户覆盖              $AUTONOMY_CONFIG_DIR 或 --config 指定
```

排查「改了不生效」的三步：确认文件名被加载（看启动日志）、确认层级（用户覆盖是否
被包默认值覆盖）、确认字段名（proto 字段名与配置文件键必须一致）。

## 命名约定

| 对象 | 约定 | 例子 |
|---|---|---|
| 域目录 | 小写下划线 | `localization` |
| 库目标 | `autonomy.<domain>` | `autonomy.planning` |
| 进程 | `autonomy.<domain>` | `autonomy.control` |
| 通道名 | 小写斜杠分层 | `/localization/odom` |
| 消息 | 大驼峰 | `Odometry`、`Costmap2D` |
| 配置 | `<用途>.pb.txt` | `controller.pb.txt` |
| 启动文件 | 小写下划线 `.launch` | `autonomy.launch` |

通道名一旦发布就不要改名：录制文件、远端订阅、监控面板都按名字索引。

## 脚本与工具

| 脚本 | 用途 |
|---|---|
| `scripts/setup_environment.bash` | 源码树环境，幂等 |
| `scripts/install_dependencies.py` | 安装指定版本依赖 |
| `scripts/validate_*.py` | 各子系统的自检 |
| `autonomy.sh` | 构建、安装、测试、模块清单 |
| `docker/build_docker_x86_64.py` | x86 镜像 |
| `docker/build_docker_aarch64.py` | ARM 镜像 |

`autonomy.sh modules` 会列出当前可构建的包与域目标，是确认「开关是否生效」最快的办法。

## 扩展一个域

新增域的最小改动集：

1. 建目录 `autonomy/<new>/`，写 `CMakeLists.txt` 与 `main.cc`。
2. 在顶层 `CMakeLists.txt` 增加 `AUTONOMY_BUILD_<NEW>` 开关，并加入域图。
3. 在 `cmake/` 的域列表里注册，保证导出与安装包含它。
4. 在 `autonomy/system/launch/` 增启动项。
5. 更新本章表格与 [01 概览](01_overview.md) 的能力地图。

漏掉第 3 步的典型症状：本机能编译，`cmake --install` 后运行时报找不到库。

## 生态边界

| 属于本仓库 | 不属于本仓库 |
|---|---|
| 通信运行时、消息、核心域、仿真、可视化 | ROS 2 发行版与 DDS 实现 |
| 驱动适配层 | 厂商 SDK 内部实现 |
| 部署脚本与镜像 | 云端服务实现 |

边界清晰才能判断问题归属：驱动不出数据，先看厂商 SDK；数据出了但通道没有，
看 `autolink` 与配置。

## 小结

仓库一章的用法是查表：找目录查第一节，找开关查第三节，找产物查第四节，加东西查
最后一节。四张表覆盖日常 80% 的「在哪」问题。

## 延伸阅读

- 构建失败排查：[02 安装](../02_Installation/00_guide.md)
- 进程编排：[04 运行部署](../04_Running/00_guide.md)
- 工具链与脚本：[18 开发工具](../18_Tools/00_guide.md)
