# Autodriver Context（本次会话结论）

> 范围：`src/autonomy/autodriver` 架构评审与落地优化——Component 化、厂商 SDK 插件化、`config_loader` 拆分、并行启动、文档同步。  
> 构建环境：Docker `SpaceHero` · `/workspace/autonomy/build/autonomy`。  
> 验证：`ctest` **44/44** 通过 · `mainboard -d dag/*.dag` 冒烟通过。  
> 日期：2026-12-02（优化落地）/ 2026-12-10（本 Context 归档）。

---

## 1. 目标与结论

| 问题 | 结论 |
|------|------|
| 驱动 / 底盘要不要迁到 Autolink `Component`？ | **要**。统一为零 Reader 的 `autolink::Component<>`，按故障域拆进程 |
| 重型厂商 SDK 是否继续链进 `libautodriver.so`？ | **否**。拆成独立插件 `.so`，按需 `dlopen`，核心库零 SDK 依赖 |
| `config_loader.cpp`（1300+ 行）怎么办？ | **拆成域文件**，保留公开 API；去掉全局可变状态 |
| 多传感 `Start()` 是否串行？ | **并行**。`autostart_ids.size() > 1` 时 `std::async` 并发 Attach |

**一句话**：传感 / 手柄 / 底盘全部 Component 化；厂商 SDK 与底盘插件同构按需加载；启动与发布路径线程安全、可观测、可故障隔离。

---

## 2. 最终架构速览

```text
┌─────────────────────────────────────────────────────────────────┐
│  launch/{l1w,jetauto}.launch  （推荐整机）                        │
│    ├─ chassis_*.dag   → JetAutoComponent / L1wComponent         │
│    ├─ lidar.dag       → LidarComponent                          │
│    ├─ camera.dag      → CameraComponent（含板载 IMU，共享 Hub）   │
│    ├─ peripherals.dag → PeripheralsComponent                    │
│    └─ joy.dag         → JoyComponent                            │
└─────────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌──────────────────┐   dlopen 按需   ┌────────────────────────────┐
│ libautodriver.so │ ──────────────► │ libautodriver_{orbbec,     │
│ 核心：Module /   │                 │   realsense,rplidar,       │
│ Manager / bridge │                 │   livox,hesai}.so          │
│ Publisher / Joy  │                 └────────────────────────────┘
└────────┬─────────┘
         │ 底盘插件（DAG 加载）
         ▼
┌────────────────────────────┐
│ libautodriver_jetauto.so   │
│ libautodriver_l1w.so       │
└────────────────────────────┘
```

| 产物 | 内容 | 链厂商 SDK？ |
|------|------|-------------|
| `libautodriver.so` | 传感编排、Registry、桥接、手柄、stub 底盘 | **否** |
| `libautodriver_{orbbec,realsense,rplidar,livox,hesai}.so` | 对应厂商驱动 + 静态 Registry 注册 | 仅各自可选 SDK |
| `libautodriver_{jetauto,l1w}.so` | 底盘驱动 + Component | L1-W 可选 Genisom SDK |
| `autodriver` CLI | 单进程调试路径（`main.cpp`） | 运行时按需加载插件 |

---

## 3. Component 与 DAG（部署模型）

全部基于**零 Reader** 的 `autolink::Component<>`（不再用空 `Proc()` 的 `TimerComponent`）。

| Component | 库 | DAG | 职责 |
|-----------|-----|-----|------|
| `SensorComponent` | `libautodriver.so` | `dag/sensors.dag` | 单进程跑 YAML 全部已启用传感 |
| `LidarComponent` | 同上 | `dag/lidar.dag` | 仅 2D/3D 激光（共享 YAML 过滤） |
| `CameraComponent` | 同上 | `dag/camera.dag` | 相机/点云 + 相机板载 IMU（同进程 `DeviceHub`） |
| `PeripheralsComponent` | 同上 | `dag/peripherals.dag` | 独立 IMU / GPS / Radar / Mic / Range |
| `JoyComponent` | 同上 | `dag/joy.dag` | DualSense → `/joy` + `/cmd_vel` |
| `ChassisComponent` | 同上 | — | 通用底盘基类 |
| `JetAutoComponent` | `libautodriver_jetauto.so` | `dag/chassis_jetauto.dag` | 幻尔 JetAuto |
| `L1wComponent` | `libautodriver_l1w.so` | `dag/chassis_l1w.dag` | 钢镚 ZSL-1W |

### 3.1 启动方式

```bash
export AUTODRIVER_PATH=$PWD/src/autonomy/autodriver
export LD_LIBRARY_PATH=$PWD/build/autonomy/lib:$LD_LIBRARY_PATH
export AUTOLINK_LIB_PATH=$PWD/build/autonomy/lib
export AUTOLINK_DAG_PATH=$AUTODRIVER_PATH/dag
export AUTOLINK_LAUNCH_PATH=$AUTODRIVER_PATH/launch

# 整机（推荐，故障隔离）
autolink launch start l1w.launch
autolink launch start jetauto.launch

# 单模态 / 单底盘
mainboard -d $AUTOLINK_DAG_PATH/lidar.dag
mainboard -d $AUTOLINK_DAG_PATH/chassis_l1w.dag

# 单进程 CLI（调试）
autodriver --config-dir "$AUTODRIVER_PATH" --config-file autodriver_hardware.yaml
```

**强制规则**：

- 不要同时跑 `autodriver` CLI 与 launch（会抢 RealSense / 串口）
- 底盘 **二选一**：`l1w` 或 `jetauto`，不要两个 chassis DAG 一起起
- 库路径必须指向 `build/autonomy/lib`（旧路径会导致符号缺失）

### 3.2 共享 YAML 模态过滤

同一份硬件 YAML 可被多个 Component 读；各模态 Component 只 Attach 本域传感器：

- `CameraComponent`：保留 `realsense` / `orbbec` 相机与其板载 IMU（同进程 Hub）
- `LidarComponent`：仅 lidar
- `PeripheralsComponent`：串口/CAN IMU、GPS、Radar、Mic、Range
- `JoyComponent`：只关心 `joy:` 段

---

## 4. 已落地优化清单

### 4.1 ChassisManager 并发与解耦

| 项 | 内容 |
|----|------|
| 数据竞争 | `HandleModeCommand` / `HandleDriverEvent` 对 `modes_` 加锁保护 |
| 死锁 | `driver_->*()` 与 Autolink `Write()` **全部移出** `mutex_`；避免 `TriggerEmergencyStop` 同步回调自锁 |
| 意图去重 | `last_applied_intent_` 避免重复 `ApplyLocomotionIntent` |
| 解耦 | 去掉对 `chassis/jetauto/driver.hpp` 的反向 include；`locomotion` / `drive_mode` 在 jetauto 驱动内派生 |

关键文件：`chassis/chassis_manager.{hpp,cpp}` · `chassis/jetauto/driver.cpp`

### 4.2 底盘 Component 化

- `ChassisComponent` ← `autolink::Component<>`
- `JetAutoComponent` / `L1wComponent` 继承并实现 `DefaultConfigPath` / `CustomizeConfig` / `OnStarted`
- DAG：`chassis_jetauto.dag` · `chassis_l1w.dag`

### 4.3 传感 / 手柄 Component + 按机型 Launch

| 新增 | 路径 |
|------|------|
| Sensor / Lidar / Camera / Peripherals | `autodriver/bridge/sensor_component.{hpp,cpp}` |
| Joy | `autodriver/joy/joy_component.{hpp,cpp}` |
| DAG | `dag/{sensors,lidar,camera,peripherals,joy}.dag` |
| Launch | `launch/l1w.launch` · `launch/jetauto.launch` · 更新 `autodriver.launch` |
| 内置 Module 快速路径 | `CreateBuiltinSensorModule()`（`mainboard` `dlopen` 时无需再找外置 library） |

### 4.4 Publisher 双通道 + 丢帧可观测

| Lane | 模态 | 行为 |
|------|------|------|
| `kLowLatencyLane` | IMU / GPS / Lidar2d / Radar / Range / Odom / Mic | 独立发布线程，不被大包饿死 |
| `kHighBandwidthLane` | Camera / Lidar3d | 独立线程消化高带宽样本 |

- 每传感器独立有界 FIFO + 轮询调度
- `DroppedCount(id)` / `TotalDroppedCount()`；限频 `AWARN`；`/diagnostics` 上报 `dropped_samples`
- 支持借用 `ComponentBase::node_` 的外部 Node 构造

文件：`autodriver/bridge/publisher.{hpp,cpp}`

### 4.5 串口重连 + SensorManager 无阻塞锁 / 热插拔

| 点 | 行为 |
|----|------|
| `SerialByteDriverBase::ReadLoop` | `ReconnectStream` 成功后调 `AfterConnect()`；致命失败置 `running_=false` |
| `Stop()` | 始终 join 可 join 的 `worker_` |
| Attach / Detach | **不**在阻塞 `Init`/`Start`/`Stop` 上持 `WriteLock`；用 `attaching_` + `stop_epoch_` |
| udev | `HandleDeviceEvent(true, device)` 把动态节点写入 `params["device"]`（以及 `/dev/` 的 `params["port"]`） |

### 4.6 Autolink `mainboard` Protobuf / AsyncLogger 竞态

- `InitRosoutBridge()`：在 `autolink::Init()` 主线程初始化
- `ShutdownRosoutBridge()`：在 `autolink::Clear()` 清理
- 消除 `dlopen` 后 `protobuf::EncodedDescriptorDatabase::DescriptorIndex::EnsureFlat` SIGSEGV

文件：`autolink/logger/log_rosout_bridge.{hpp,cpp}` · `autolink/init.cpp`

### 4.7 预存测试修复

- `test_compensator_calibration`：扫尾帧平移期望符号 `-1.0f`；rad YAML 用 `setprecision(15)`
- `test_hub`：两个 IMU 都 Push 后再 `hub.Start()`

---

## 5. 本次收尾项（1–4）详解

### 5.1 厂商 SDK → 可选插件 `.so`

**机制**：`backend_plugin_loader.{hpp,cpp}`

```text
AttachSensor → EnsureBackendPluginLoaded(backend)
  → 映射 backend → libautodriver_<vendor>.so
  → 搜索顺序：plugin_dir → libautodriver.so 同级(dladdr) → AUTOLINK_LIB_PATH → 默认名
  → dlopen(RTLD_NOW | RTLD_GLOBAL)，每库进程内只加载一次
```

| backend | 插件库 | 别名 |
|---------|--------|------|
| `realsense` | `libautodriver_realsense.so` | — |
| `orbbec` | `libautodriver_orbbec.so` | — |
| `hesai` | `libautodriver_hesai.so` | `pandar` |
| `livox` | `libautodriver_livox.so` | — |
| `rplidar` | `libautodriver_rplidar.so` | `slamtec` |

CMake：`AUTODRIVER_WITH_{REALSENSE,ORBBEC,RPLIDAR,LIVOX,HESAI_SDK}` 只影响对应插件；未找到 SDK **不挡编译**（驱动以 stub/降级路径存在）。

验证：`ldd libautodriver.so` 无任何 RealSense/Orbbec/Hesai/Livox/RPLidar SDK。

### 5.2 `config_loader` 按域拆分

| 文件 | 行数约 | 职责 |
|------|--------|------|
| `config_loader.hpp` | 公开 API | `LoadConfig(...)` 不变 |
| `config_loader_internal.hpp` | ~70 | 内部标量/参数辅助 + 域解析声明 |
| `config_loader.cpp` | ~480 | 路径解析、hotplug/alignment/compensator、`LoadConfig` |
| `config_loader_sensor.cpp` | ~480 | 传感器组、折叠相机、混合 lidar、旧扁平格式 |
| `config_loader_chassis.cpp` | ~160 | `chassis:` |
| `config_loader_joy.cpp` | ~100 | `joy:` + DualSense profile |

**并发修复**：删除全局 `g_config_search_root`，改为显式传 `config_search_root`——多 Component 并行读 YAML 无竞争。

### 5.3 `SensorManager::Start()` 并行 autostart

```cpp
if (autostart_ids.size() <= 1) {
  // 串行
} else {
  // std::async(std::launch::async) 并发 AttachSensorImpl
}
```

- 硬件 `Init`/`Start`/`Stop` 并行、无持全局写锁
- `sink_mutex_` **仅**串行化 `SampleSink::{HandleSensorAttach,HandleSensorDetach}`
- 单测：`SensorManagerTest.ParallelAutostartRunsConcurrently`（3×80ms → 期望 &lt;200ms）
- 单测：`SensorManagerTest.DynamicBackendPluginLoadsOnDemand`（不链 hesai 库，验证运行时 `dlopen`）

### 5.4 文档同步

已更新：

- `autodriver/README.md`
- `docs/source/06_autodriver/02_overview.md`
- （此前）`chassis/README.md` 与 Component / DAG 对齐

覆盖：Component 表、插件库、双通道 Publisher、并行启动、`l1w`/`jetauto` launch、源码树。

---

## 6. 分层职责（最终）

| 层 | 代码 | 职责 |
|----|------|------|
| 配置 | `config_loader*.cpp` | YAML → `Config`；无全局状态 |
| 插件加载 | `backend_plugin_loader.*` | 按 backend 按需 `dlopen` |
| 编排 | `SensorManager` / Hub / udev | 并行 Attach、热插拔、对齐旁路 |
| Component | `bridge/sensor_component.*` · `joy/*` · `chassis/*_component.*` | `mainboard` 运行时 + YAML 过滤 |
| 模态 | `modules.cpp` | `*Module` + `CreateBuiltinSensorModule` |
| 工厂 | `*BackendRegistry` | `backend` → Creator |
| 驱动 | `camera|lidar|…/<vendor>/` · `chassis/<vendor>/` | `SensorDriver` / `ChassisDriver` |
| 发布 | `bridge::Publisher` | 双通道 + 按传感器队列 + 丢帧诊断 |
| 本体 | `ChassisManager` | cmd_vel / mode / tool / state / odom / event（驱动与 Write 在锁外） |

---

## 7. 关键文件索引

### 7.1 核心与编排

| 路径 | 职责 |
|------|------|
| `autodriver/sensor_manager.{hpp,cpp}` | 并行 Start、无阻塞锁 Attach、插件触发、udev |
| `autodriver/backend_plugin_loader.{hpp,cpp}` | 厂商插件库名映射与 `dlopen` |
| `autodriver/config_loader*.{hpp,cpp}` | 拆分后的 YAML 加载 |
| `autodriver/modules.cpp` | 内置 Module + CLASS_LOADER 注册 |
| `autodriver/bridge/publisher.{hpp,cpp}` | 双通道发布与丢帧统计 |
| `autodriver/bridge/sensor_component.{hpp,cpp}` | Sensor / Lidar / Camera / Peripherals Component |
| `autodriver/joy/joy_component.{hpp,cpp}` | JoyComponent |
| `chassis/chassis_manager.{hpp,cpp}` | 底盘编排、锁外驱动调用、意图去重 |
| `chassis/chassis_component.{hpp,cpp}` | 通用 ChassisComponent |
| `chassis/jetauto/*` · `chassis/l1w/*` | 底盘插件库 + Component |

### 7.2 构建 / 部署

| 路径 | 职责 |
|------|------|
| `CMakeLists.txt` | 核心库排除厂商源；五个传感插件目标；测试依赖 |
| `BUILD.bazel` | 补充 `-ldl`；与 CMake 插件模型对齐时需同步维护 |
| `dag/*.dag` | 传感模态 + joy + chassis |
| `launch/{l1w,jetauto,autodriver}.launch` | 整机 / 通用启动 |

### 7.3 Autolink（相关修复）

| 路径 | 职责 |
|------|------|
| `autolink/logger/log_rosout_bridge.*` | Rosout 桥主线程 Init / Clear |
| `autolink/init.cpp` | 调用 Init/Shutdown RosoutBridge |

### 7.4 关键单测

| 测试 | 覆盖 |
|------|------|
| `test_manager` | Component 过滤、并行 Start、动态插件加载、Publisher 丢帧 |
| `test_config` / `test_config_loader` | 拆分后 loader 行为兼容 |
| `test_hesai_sdk_dispatch` / `test_stream_lidar_base` | 依赖 `autodriver_hesai`（及 livox）链接 |
| `test_camera_backend_registry` | 依赖 `autodriver_orbbec` + `autodriver_realsense`（`--no-as-needed`） |
| `test_chassis_*` / `test_jetauto_*` / `test_l1w_*` | 底盘抽象与插件 |

---

## 8. 构建与验证

```bash
# 在 SpaceHero 内
cmake --build /workspace/autonomy/build/autonomy -j"$(nproc)" \
  --target autodriver autodriver_main \
         autodriver_orbbec autodriver_realsense \
         autodriver_rplidar autodriver_livox autodriver_hesai \
         autodriver_jetauto autodriver_l1w

export LD_LIBRARY_PATH=/workspace/autonomy/build/autonomy/lib:/usr/local/lib:$LD_LIBRARY_PATH
ctest --test-dir /workspace/autonomy/build/autonomy/autodriver --output-on-failure
# 期望：100% tests passed, 0 tests failed out of 44

# 核心库无厂商 SDK
ldd /workspace/autonomy/build/autonomy/lib/libautodriver.so \
  | grep -iE 'realsense|orbbec|hesai|livox|rplidar' || echo 'clean'

# DAG 冒烟
timeout -s INT 1.5s mainboard -d "$AUTOLINK_DAG_PATH/lidar.dag"
timeout -s INT 1.5s mainboard -d "$AUTOLINK_DAG_PATH/joy.dag"
```

CMake 开关（默认多为 OFF，缺 SDK 不挡编）：

| 选项 | 作用 |
|------|------|
| `AUTODRIVER_WITH_REALSENSE` | 链 librealsense2 → `libautodriver_realsense.so` |
| `AUTODRIVER_WITH_ORBBEC` | 链 OrbbecSDK → `libautodriver_orbbec.so` |
| `AUTODRIVER_WITH_RPLIDAR` | 链 rplidar_sdk → `libautodriver_rplidar.so` |
| `AUTODRIVER_WITH_LIVOX` | 链 Livox SDK1/2 → `libautodriver_livox.so` |
| `AUTODRIVER_WITH_HESAI_SDK` | 链 HesaiLidar_SDK_2.0 → `libautodriver_hesai.so`（XT32 UDP 不依赖） |
| `AUTODRIVER_WITH_GENISOM_L1W` / `GenisomL1w_ROOT` | L1-W HighLevel SDK |

---

## 9. 勿回归清单

1. **不要**把 RealSense / Orbbec / Hesai SDK / Livox / RPLidar 再链回 `libautodriver.so`
2. **不要**在 `ChassisManager` 持锁期间调用 `driver_->*()` 或 Autolink `Write()`（会死锁 / 堵 `/cmd_vel`）
3. **不要**在 `SensorManager` 持 `WriteLock` 跨阻塞 `Init`/`Start`/`Stop`
4. **不要**恢复 `config_loader` 全局 `g_config_search_root`（多 Component 并发不安全）
5. **不要**把底盘 / 传感再改回空 `Proc()` 的 `TimerComponent`
6. **不要**同时启动两个底盘 DAG，或同时跑 CLI `autodriver` 与 launch
7. **不要**拆散 `CameraComponent` 里相机与板载 IMU 同进程约束（`DeviceHub` 共享）
8. **不要**让高带宽相机/3D 点云与 IMU 共用单一发布队列（必须保持双通道）
9. 厂商插件测试若只测 Registry 静态注册，需 `DEPENDENCIES` 对应插件 + 必要时 `-Wl,--no-as-needed`
10. Autolink：`InitRosoutBridge` 必须在主线程 `Init`，禁止回到异步 logger 里懒初始化 descriptor

---

## 10. 话题 / 通道速查

| 通道 | 方向 | 说明 |
|------|------|------|
| `/cmd_vel` | 入（底盘 / 手柄） | `TwistStamped` |
| `/chassis/mode` · `/chassis/mode_state` | 入 / 出 | arm、stand/walk/wheel、estop… |
| `/chassis/tool` | 入 | L1-W 等工具指令 |
| `/robot_state` · `/odom` · `/robot_event` | 出 | 本体状态 |
| `/chassis/capability` | 出 | 能力 JSON |
| `/joy` | 出 | DualSense |
| `/diagnostics` | 出 | 含 `dropped_samples` |
| 传感 `channel:` | 出 | 见各 YAML；相机旁路 `camera_info` |

详细 YAML：`docs/source/06_autodriver/02_overview.md` · 本体：`chassis/README.md` · 架构：`docs/source/06_autodriver/02_overview.md`。

---

## 11. 相关文档入口

| 文档 | 用途 |
|------|------|
| [`autodriver/README.md`](../autodriver/README.md) | 总览、构建、启动 |
| [`docs/source/06_autodriver/02_overview.md`](../docs/source/06_autodriver/02_overview.md) | 分层、Registry、Component、插件 |
| [`docs/source/06_autodriver/03_ops.md`](../docs/source/06_autodriver/03_ops.md) | 进程与 DualSense |
| [`docs/source/06_autodriver/01_chassis_hal.md`](../docs/source/06_autodriver/01_chassis_hal.md) | 底盘通道与 DAG |
| [`chassis/README.md`](../autodriver/chassis/README.md) | 六概念抽象 + JetAuto / L1-W |
| [`docs/source/06_autodriver/04_sensors.md`](../docs/source/06_autodriver/04_sensors.md) | JT128 / 校正 / 网络 |

---

## 12. 会话时间线（摘要）

1. 架构评审：驱动与底盘是否 Component 化 → **全面落地**  
2. ChassisManager 锁 / 死锁 / 意图去重 / jetauto 解耦  
3. 传感与手柄 Component + 模态 DAG + 按机型 launch  
4. Publisher 双通道与丢帧诊断；串口重连；Manager 无阻塞锁热插拔  
5. Autolink Rosout/Protobuf 竞态修复；相关单测修复  
6. **收尾 1–4**：厂商插件 `.so`、`config_loader` 拆分、并行 Start、文档更新  
7. 本文件归档于 `src/autonomy/.context/autodriver.md`
