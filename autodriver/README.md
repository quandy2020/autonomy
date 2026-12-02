# Autodriver

统一硬件 HAL：**传感** + **本体（chassis）** + **手柄遥操**。YAML 配置 → 采集/执行 → Autolink。

- Module 按模态固定；Driver 按厂商 Registry 插拔
- 版本：`autodriver -V`（构建时刷新 [`version.json`](version.json)）
- 详设：[`docs/`](docs/source/index.md) · 本体：[`chassis/README.md`](chassis/README.md)

## 一览

| 域 | 路径 | 做什么 |
|---|---|---|
| 传感 | `autodriver/{camera,lidar,…}/` | `SensorDriver` → `SensorComponent` / 按模态 Component → Autolink |
| 本体 | [`chassis/`](chassis/README.md) | `/cmd_vel` + mode/tool → `ChassisComponent` → `RobotState` / odom / event |
| 手柄 | `autodriver/joy/` | DualSense → `JoyComponent` → `/joy` + `/cmd_vel`（左摇杆前后，右摇杆转向） |
| 启动 | [`launch/`](launch/) · [`dag/`](dag/) | 按整机启动 [`l1w.launch`](launch/l1w.launch) / [`jetauto.launch`](launch/jetauto.launch)（多进程 DAG 故障隔离）或单进程 `autodriver` |

## 传感（摘要）

| 模态 | backend（已实现） | 插件库 / 备注 |
|---|---|---|
| 相机 / 点云 | `realsense`（D455）、`orbbec`（Gemini 330） | `libautodriver_{realsense,orbbec}.so`（按需 `dlopen`，可选 SDK） |
| 2D 激光 | `rplidar`（`slamtec`） | `libautodriver_rplidar.so`（A1/A2/A3；可选 rplidar_sdk） |
| 3D 激光 | `velodyne`、`hesai`（`pandar`）、`livox` | `libautodriver_{hesai,livox}.so`（Hesai XT32 UDP + 可选 SDK2.0；Livox SDK1/2） |
| IMU / GPS | `serial` / `can` | 内置于 `libautodriver.so`（NMEA、WitMotion 等） |
| Radar | `icl1122`（EVB1122 串口）、`conti`（stub） | 内置于 `libautodriver.so` |
| Mic / Range | stub | 占位 |

完整表与排障：[`docs/source/sensor/`](docs/source/sensor/index.md) · [Hesai / JT128](docs/source/sensor/lidar/hesai.md)。

## Autolink Component 与 DAG

所有运行时节点均基于无 Reader 的 `autolink::Component<>`（零无用定时轮询）：

| Component | 库 | DAG | 职责 |
|---|---|---|---|
| `SensorComponent` | `libautodriver.so` | [`dag/sensors.dag`](dag/sensors.dag) | 单进程运行 YAML 中全部已启用传感 |
| `LidarComponent` | `libautodriver.so` | [`dag/lidar.dag`](dag/lidar.dag) | 仅加载 2D/3D 激光雷达（共享同一 YAML 过滤） |
| `CameraComponent` | `libautodriver.so` | [`dag/camera.dag`](dag/camera.dag) | 仅加载相机/点云及相机内置 IMU（同进程共享 `DeviceHub`） |
| `PeripheralsComponent` | `libautodriver.so` | [`dag/peripherals.dag`](dag/peripherals.dag) | 独立 IMU / GPS / Radar / Mic / Range |
| `JoyComponent` | `libautodriver.so` | [`dag/joy.dag`](dag/joy.dag) | DualSense 手柄遥操（与重型传感隔离） |
| `JetAutoComponent` | `libautodriver_jetauto.so` | [`dag/chassis_jetauto.dag`](dag/chassis_jetauto.dag) | JetAuto 底盘控制 |
| `L1wComponent` | `libautodriver_l1w.so` | [`dag/chassis_l1w.dag`](dag/chassis_l1w.dag) | 钢镚 ZSL-1W 底盘控制 |

## 底盘

| backend | 库 / Component | 配置 | DAG |
|---|---|---|---|
| `stub` | 链入 `libautodriver.so` | YAML `backend: stub` | — |
| `jetauto` | `libautodriver_jetauto.so` · `JetAutoComponent` | [`config/chassis/jetauto.yaml`](config/chassis/jetauto.yaml) | [`dag/chassis_jetauto.dag`](dag/chassis_jetauto.dag) |
| `l1w` | `libautodriver_l1w.so` · `L1wComponent` | [`config/chassis/l1w.yaml`](config/chassis/l1w.yaml) | [`dag/chassis_l1w.dag`](dag/chassis_l1w.dag) |

- **JetAuto**：幻尔 RRC USB；麦轮 `omni` / 差分 `differential`
- **L1-W**：钢镚 ZSL-1W 全 HighLevel（`stand`/`wheel`→move、`walk`→crawl；tools `lie`/`passive`/`attitude`…）；有线默认 `192.168.168.168`；可选 `-DGenisomL1w_ROOT=`

细项：[chassis](chassis/README.md) · [L1-W](chassis/l1w/README.md)

## 运行

### CMake

```bash
# 仓库根构建
cmake --build build/autonomy -j"$(nproc)" --target autodriver autodriver_main

export AUTODRIVER_PATH=$PWD/src/autonomy/autodriver   # 或 $PWD/autodriver
export LD_LIBRARY_PATH=$PWD/build/autonomy/lib:$LD_LIBRARY_PATH
export PATH=$PWD/build/autonomy/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$AUTODRIVER_PATH/launch
export AUTOLINK_DAG_PATH=$AUTODRIVER_PATH/dag
export AUTOLINK_LIB_PATH=$PWD/build/autonomy/lib
```

### Bazel

`autodriver/` 是独立 Bazel 工程。需要先用 CMake 装好 `autolink` / `automsgs`。推荐用包装脚本：

```bash
cd src/autonomy/autodriver
export AUTONOMY_PREFIX=$PWD/../../../install/autonomy   # 可省略：脚本会自动探测
./autodriver.sh build
./autodriver.sh test
./autodriver.sh install --prefix ./install
```

等价的裸 bazel 命令：

```bash
bazel build //:autodriver //:autodriver_bin //:autodriver_jetauto //:autodriver_l1w
bazel test //...
```

| 目标 | 含义 |
|---|---|
| `//:autodriver` | `libautodriver`（传感 + chassis 核心） |
| `//:autodriver_bin` | 进程二进制（安装名为 `autodriver`） |
| `//:autodriver_jetauto` / `//:autodriver_l1w` | 底盘插件 `.so` |
| `//:test_*` | 单测 |

| 方式 | 命令 | 说明 |
|---|---|---|
| 整机 Launch（L1-W） | `autolink launch start l1w.launch` | `chassis_l1w` + `lidar` + `camera` + `peripherals` + `joy` 独立进程 |
| 整机 Launch（JetAuto） | `autolink launch start jetauto.launch` | `chassis_jetauto` + `lidar` + `camera` + `peripherals` + `joy` 独立进程 |
| 通用 Launch | `autolink launch start autodriver.launch` | 传感 DAG + 底盘 DAG（默认 L1-W，可按注释切换 JetAuto） |
| 单模态 / 单底盘 | `mainboard -d $AUTOLINK_DAG_PATH/lidar.dag` | 可任选 `sensors`/`lidar`/`camera`/`peripherals`/`joy`/`chassis_*.dag` |
| 单进程 CLI | `autodriver` | 读 `config/autodriver_hardware.yaml`（默认 `chassis.enable: false`） |
| DualSense | `joy.enable` + `bluetooth_connect`，或 `--pair-joy` | 正常启动即可连蓝牙；`--pair-joy` 会清掉旧绑定后退出 |

手柄细节：[`docs` · 使用](docs/source/guide/usage.md#21-dualsense-遥操) · [配置 · joy](docs/source/guide/configuration.md#41-手柄遥操joy默认索尼-dualsenseps5)。

**整机按机型选 launch**：L1-W 用 [`launch/l1w.launch`](launch/l1w.launch)，JetAuto 用 [`launch/jetauto.launch`](launch/jetauto.launch)。不要同时跑 `autodriver` 与 launch（会抢 RealSense / 串口）。旧库路径会导致符号缺失 → 用 `build/autonomy/lib`。

| CMake | 作用 |
|---|---|
| `AUTODRIVER_WITH_{REALSENSE,ORBBEC,RPLIDAR,LIVOX}` | 传感 SDK（默认多为 OFF；未找到不挡编译） |
| `AUTODRIVER_WITH_HESAI_SDK` | 链入 HesaiLidar_SDK_2.0（JT128 / OT128 等；默认 OFF） |
| `GenisomL1w_ROOT` | 可选 L1-W HighLevel SDK |

### Hesai JT128（摘要）

```bash
./scripts/install_hesai_lidar_sdk.sh
# 重编：-DAUTODRIVER_WITH_HESAI_SDK=ON

# 主机网口与雷达同网段（例 192.168.1.100 ↔ 192.168.1.201），需 LOWER_UP
export AUTODRIVER_PATH=$PWD/src/autonomy/autodriver
export LD_LIBRARY_PATH=$PWD/build/autonomy/lib:$LD_LIBRARY_PATH
autodriver --config-dir "$AUTODRIVER_PATH" --config-file examples/jt128_verify.yaml
```

- 配置：[`config/lidar/hesai/jt128.yaml`](config/lidar/hesai/jt128.yaml) · 验证：[`config/examples/jt128_verify.yaml`](config/examples/jt128_verify.yaml)
- 必配角度校正（`use_ptc_connected` 或 `correction_file_path`），否则点云扁平
- 出厂常广播到 `255.255.255.255:2368` → `host_ip_address` 留空
- 话题：点云 `/lidar/jt128/points`，IMU `/lidar/jt128/imu`（`send_imu: true`）
- autoviz：Fixed Frame **`hesai_jt128`**
- 详文：[docs · Hesai](docs/source/sensor/lidar/hesai.md)

## 目录

```text
autodriver/     传感 HAL + joy + bridge Component + 按需插件加载器
chassis/        stub · jetauto · l1w + ChassisManager + ChassisComponent
dag/            sensors · lidar · camera · peripherals · joy · chassis_{jetauto,l1w}.dag
config/         YAML（chassis/ joy/ 厂商 params）
launch/         l1w.launch · jetauto.launch · autodriver.launch
docs/ test/ scripts/ examples/
```

## 文档

| | |
|---|---|
| [快速开始](docs/source/guide/quickstart.md) | 构建 / 环境 / launch |
| [使用](docs/source/guide/usage.md) · [配置](docs/source/guide/configuration.md) | 进程、YAML |
| [后端](docs/source/guide/backends.md) · [架构](docs/source/guide/architecture.md) | Registry、加厂商 |
| [本体](docs/source/guide/chassis.md) | chassis 通道、DAG、JetAuto / L1-W |
| [传感器](docs/source/sensor/index.md) · [Hesai / JT128](docs/source/sensor/lidar/hesai.md) | 厂商手册 |
| [FAQ](docs/source/faq.md) | 排障 |

```bash
cd docs && pip install -r requirements.txt && mkdocs serve
```

## 许可证

Apache-2.0。厂商 SDK 各从其许可证。
