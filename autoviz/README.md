# Autoviz

Autonomy 原生 3D 机器人可视化工具，**零 ROS 依赖**，直接接入 **Autolink** 通信层，**跨平台**：Linux / **macOS** / Windows 独立部署。

> 文档：[Autoviz 指南](../docs/source/08_autoviz/00_guide.md) · macOS：[deploy/macos/README.md](deploy/macos/README.md) · English quickstart: [Standalone Components Guide](../docs/STANDALONE_COMPONENTS.md#2-autoviz--cross-platform-native-3d-robot-visualizer)

## 定位

| 维度 | Autoviz | Autolink Bridge | RViz2 |
|------|------|-----------------|-------|
| 形态 | 原生桌面（Qt + OpenGL） | WebSocket 转发 | ROS 2 桌面 |
| 通信 | Autolink 直连 | Autolink → WebSocket | rclcpp |
| 部署 | 单可执行文件 + lib | 服务进程 | 完整 ROS 2 栈 |
| 平台 | Linux · macOS · Windows | 服务端 | 主要为 Linux |

## 目录结构

独立 CMake 工程，基于 [autocmake](../autocmake/)：

```text
autoviz/
├── CMakeLists.txt       # autocmake_project / binary / package
├── package.xml          # 依赖清单（autolink、automsgs、…）
├── cmake/
│   ├── Functions.cmake        # 源码收集 / Ogre / 桌面安装
│   └── apply_ogre_patches.sh
├── autoviz/             # C++ 源码
└── resources/
```

## 构建

依赖：Qt 6、**Ogre 1.x**（默认 auto-vendor 1.12.10）、**automsgs**、**autolink**、内嵌 fkYAML。**不链接** ROS / rviz / `libautonomy`。视口为 Ogre，不使用纯 OpenGL 后端。

### colcon / autocmake 工作空间

在 workspace 根目录（含 `src/autonomy/autoviz/package.xml`）：

```bash
colcon build --packages-select autoviz --cmake-args -DAUTOLINK_BUILD_PYTHON=ON
source install/setup.bash
autoviz   # 或 ./install/autoviz/bin/autoviz
```

或：

```bash
../autocmake/scripts/autocmake build --base-path . --packages-select autoviz
```

仅编译 `autonomy` 主包时若仍需超项目内嵌：

```bash
colcon build --packages-select autonomy --cmake-args -DBUILD_AUTOVIZ=ON
```

| 平台 | 依赖安装 | 构建要点 |
|------|----------|----------|
| **Linux** | `qt6-base-dev` `qt6-websockets-dev` `libqt6svg6-dev` … | `cmake -B build && cmake --build build --target autoviz_app` |
| **macOS** | `brew install qt@6 cmake ninja …` | `-DCMAKE_PREFIX_PATH="$(brew --prefix qt@6)"`，详见 [deploy/macos](deploy/macos/README.md) |
| **Windows** | MSVC + Qt6 安装器 | `-DCMAKE_PREFIX_PATH=C:\Qt\6.x\msvc2019_64`，见 [deploy/windows](deploy/windows/README.md) |

```bash
cd src/autonomy/autoviz   # 或本仓库 autoviz/
cmake -B build
cmake --build build --target autoviz_app
./build/bin/autoviz          # 链接 build/lib/libautoviz.*
```

macOS 示例：

```bash
cmake -B build -DCMAKE_PREFIX_PATH="$(brew --prefix qt@6)"
cmake --build build --target autoviz_app
./build/bin/autoviz
```

或使用工具脚本：

```bash
python3 tools/configure.py && python3 tools/build.py
```

仍可作为 Autonomy 超项目子目录构建：`cmake -B build -DBUILD_AUTOVIZ=ON`（自 `src/autonomy` 目录）。

### 连接远程 Autolink Bridge

Autolink 主机运行独立的 `autolink_bridge`。Autoviz 可通过以下方式连接，并从远端发现和订阅话题。

```bash
autoviz --bridge-url wss://robot.example:8765/ --bridge-token-file /path/to/token
```

服务端默认使用 `protobuf` 出站编码。服务端使用 JSON 模式并声明 `subscriptionProtobuf` 时，Autoviz 会为带 Protobuf 描述符的频道请求原生编码。调试本机时可使用 `ws://127.0.0.1:8765/`。WSS 使用系统信任链验证证书。此模式将频道选择器、显示和 TF 订阅接到远端，断线后会恢复订阅。服务面板可调用远端服务，服务端须配置 `--call-service-whitelist`。断线时未完成的调用返回失败。

可重复传入 `--bridge-latest-topic /camera/image`、`--bridge-latest-topic /lidar/points`，为指定话题请求最新样本模式。仅在服务端声明 `subscriptionLatestOnly` 时启用。对每个选中的话题，服务端最多保留一个待发送样本。

服务端声明 `subscriptionMaxPayload` 时，Autoviz 会协商单条话题消息的上限，含订阅头共 32 MiB。超限样本在服务端跳过，可在诊断窗口查看计数。

通过 **Bridge → Diagnostics** 可手动刷新服务端诊断。窗口显示当前连接的发送与丢帧计数、限频和样本合并计数，以及服务端报告的控制和资源请求积压。声明 `diagnostics` 时可选频道并读取 `getChannelDiagnostics`；声明 `subscriptionRateLimit` 时可对该话题设置 `minIntervalMs`。声明 `serviceCallEvents` 时可监视本连接的服务调用事件。关闭窗口后取消事件订阅。服务端拒绝订阅时，窗口会显示最近一次拒绝涉及的话题和原因。

服务端启用 `--publish-time` 后，**Time** 面板中的 **Bridge Time** 显示最新收到的远端时间。断线或连续两秒未收到时钟时清空该读数。本地时间、回放和 TF 继续使用已有时钟逻辑。

打开 **Channel Graph** 可查看服务端报告的节点、话题发布与订阅、服务提供方与调用方。支持原有筛选项和节点详情。服务端支持图增量和重新同步时，客户端在收到首个完整快照后应用后续增量。版本断档时自动请求完整快照。其他服务端继续发送完整图快照。多个可见面板共用一个订阅，关闭最后一个面板时退订，断线重连后恢复订阅。

发布面板支持手动单次发布和循环发布，服务端须配置 `--client-topic-whitelist`。声明 `clientPublishAck` 时使用带确认的二进制请求（opcode `0x03` / `0x04`），帧头与载荷合计最多 16 MiB，单次发布在 `publishResult` 后显示成功。未声明 Ack 时使用无确认二进制帧（opcode `0x01`），发送成功即完成本地发布。消息类型为 `autolink.message.RawMessage` 且服务端声明 `clientPublishRaw` 时，公告 `encoding: raw`，不附带 schema。循环发布通过复选框手动启动，复用一个远端发布端；有 Ack 时上一条样本未确认则跳过当前节拍。断线、超时或服务端拒绝时停止，重连和加载配置时需手动重新启动。远程遥控仍待接入。

发布面板刷新话题后会列出已发现的自定义 Protobuf 类型。向目录中尚未公告的话题发布时，若服务端声明 `clientPublishSchema`，客户端可随消息公告提供对应的描述符及其依赖。服务端仍会核对发布白名单和已知类型定义。

通过 **Bridge → Remote parameters** 可查看服务端白名单允许访问的参数。过滤框可填写逗号分隔的参数名，刷新时随 `getParameters.parameterNames` 下发（最多 64 项）。服务端开启 `--allow-parameter-write` 后，可选中一行、输入 JSON 值并应用。若服务端声明 `parameterUnset`，可通过 **Delete…** 确认删除所选参数。服务端确认写入或删除成功后，界面会重新读取远端值。服务端支持参数订阅时，勾选 **Watch selected** 监听当前行，或勾选 **Watch all**（空 `parameterNames`）监听已发现参数。二者互斥。重连后恢复当前监听。收到更新时，表格会显示远端值，编辑框保留尚未提交的输入。

通过 **Bridge → Download resource** 可下载服务端允许访问的 `asset://` 或 `package://` 文件。服务端需要配置 `--asset-root`。支持 `assetRanges` 和 `assetVersions` 时，客户端下载前读取文件大小和版本，随后每段最多读取 8 MiB，并校验同一版本。声明 `assetMetadata` 时，探测请求使用 `metadataOnly`，不带字节范围。未声明该能力时，探测请求读取偏移 0、长度 1 的 JSON 元数据。完整下载成功后才替换目标文件。连接旧服务端时使用单次二进制下载，单文件最多 8 MiB。

在 **Robot Model** 的 File 来源中，可填写 `asset://models/robot.urdf` 或 `package://robot_description/urdf/robot.urdf`。Description Topic 也可提供同样的 URDF URI。客户端会经 Bridge 下载 URDF 和其中直接引用的网格、纹理，再交给现有加载器。支持 OBJ 的首个 `mtllib`、MTL 的漫反射纹理 `map_Kd`，以及 COLLADA 图片库中的外部图片。COLLADA 贴图由现有的 Assimp 渲染路径读取。相对路径以包含该引用的文件所在目录为基准。每个模型最多暂存 256 个依赖和 256 MiB 的依赖数据。

Description Topic 直接发送 URDF XML 时，若服务端提供资源访问，模型也可使用 `asset://` 和 `package://` 引用。内联 XML 没有源文件目录，远端资源应写完整 URI。配置中的远端 URDF 会等到连接握手完成再加载，失败的加载会在下次重连后重试一次。

## 远程连接验证

| 路径 | 接入方式 | 验证入口 |
|---|---|---|
| 话题、描述符、时钟、连接图 | 频道选择器、Time、Channel Graph | 客户端协议测试与服务端冒烟脚本 |
| 服务、参数、发布 | Service、Remote parameters、Publish | 客户端协议测试与原生节点回显 |
| 文件资源 | Bridge → Download resource | 客户端完整性测试与服务端白名单用例 |
| 运行诊断 | Bridge → Diagnostics | 客户端关联响应测试与服务端慢连接用例 |

远程遥控仍待接入。

```bash
# 在 Autolink 产物目录中的两个终端分别启动
./bin/examples/autolink_example_bridge_fixture bridge_demo
./bin/autolink_bridge --host 127.0.0.1 --port 8765

# 在 Autoviz 产物目录中连接
./bin/autoviz --bridge-url ws://127.0.0.1:8765/
```

## 相关文档

- [指南](../docs/source/08_autoviz/00_guide.md)
- [架构总览](../docs/source/08_autoviz/05_architecture.md)
- [快速开始](../docs/source/08_autoviz/02_quickstart.md) · [配置](../docs/source/08_autoviz/04_configuration.md)
- [RViz2 与 ROS 2](../docs/source/08_autoviz/07_rviz2_ros2.md)
- [Autolink Bridge](../autolink/docs/source/tools/bridge.md)
