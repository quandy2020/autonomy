# 传感器接入手册

相机与激光按 `backend` 插拔，每个厂商的细项参数在 `config/camera/<vendor>/` 与 `config/lidar/<vendor>/`。
主配置里只写条目，细项由 `params_file` 合并，条目内字段覆盖文件内容。

## 支持矩阵

| 模态 | YAML 键 | backend | 状态 |
|---|---|---|---|
| 相机 / 点云 / 板载 IMU | `camera`（折叠） | `realsense`、`orbbec` | 已实现 |
| 2D 激光 | `lidar_2d` | `rplidar`（alias `slamtec`） | 已实现 |
| 3D 激光 | `lidar_3d` | `velodyne`（alias `udp`）、`hesai`（alias `pandar`）、`livox` | 已实现 |
| IMU / GPS | `imu`、`gps` | `serial`、`can`、板载 | 已实现 |
| Radar / 麦克风 / 双目 / 测距 | 对应键 | `stub` 或仅 Attach | 只有消息层 |

「已实现」指 Registry 能创建采集驱动，仍可能依赖本机 SDK；这类条目只注册了消息类型，没有真实采集路径。

## 相机

RealSense 以 D455 为主，Orbbec 以 Gemini 330 为主，两者的折叠语法相同。折叠后展开的通道 id 是
`camera/<name>_<stream>`、`camera/<name>_points`、`imu/<name>_imu`，与两家 ROS 驱动的命名对齐。

```yaml
camera:
  - name: realsense_d455
    enable: true
    backend: realsense
    params_file: camera/realsense/d455.yaml
    width: 848
    height: 480
    fps: 30
    streams:
      - {stream: color, channel: /camera/color/image_raw, frame_id: camera_color_optical_frame}
      - {stream: depth, channel: /camera/depth/image_rect_raw, frame_id: camera_depth_optical_frame}
    point_clouds:
      - {name: points, channel: /camera/depth/color/points, frame_id: camera_depth_optical_frame}
    imu:
      channel: /camera/imu
      frame_id: camera_imu_optical_frame
```

| 项 | RealSense | Orbbec |
|---|---|---|
| 安装脚本 | `scripts/install_realsense_sdk.sh` | `scripts/install_orbbec_sdk.sh` |
| 源码编译回退 | `REALSENSE_SDK_METHOD=source` | `ORBBEC_SDK_METHOD=source` |
| CMake 开关 | `AUTODRIVER_WITH_REALSENSE` | `AUTODRIVER_WITH_ORBBEC` |
| 参数样例 | `config/camera/realsense/d455.yaml` | `config/camera/orbbec/gemini_330.yaml` |

两家默认都占用 `/camera/*`，同机只能启用其中一个。RealSense 必须走 USB3 且用户有设备权限；
Orbbec 找不到 SDK 时 `Create` 返回 `nullptr`，退化成 stub 且不报错。

## 3D 激光

三种后端的点云布局一致，都是 `point_step=24`（x, y, z, intensity, timestamp），算法侧无需分支。

| backend | 机型 | 参数目录 | 依赖 |
|---|---|---|---|
| `velodyne` | VLP-16 | `config/lidar/velodyne/` | 无，自研 UDP |
| `hesai` | XT32（UDP）、JT128（SDK） | `config/lidar/hesai/` | JT128 需 HesaiLidar_SDK_2.0 |
| `livox` | Mid-360 / HAP / Avia2（SDK2）、Mid-40/70 / Horizon（SDK1） | `config/lidar/livox/` | 官方 Livox SDK |

Hesai 分两条路径：`model` 属于 XT32 族且未设 `use_sdk` 时走自研 UDP；否则走 SDK，JT128 属于后者。
JT128 出厂把点云发到 `255.255.255.255:2368`，此时 `host_ip_address` 必须留空，让 SDK 绑 `0.0.0.0`。

JT128 缺竖直角表时点云是扁平同心圆。两种修法：`use_ptc_connected: true` 从雷达拉校正（推荐），
或用 `correction_file_path` 指本机校正文件。`jt128.yaml` 默认 `send_imu: true`，IMU 通道由点云通道推导。

Livox 按 `sdk: "2"` 或 `sdk: "1"` 选代际，两代在同一进程内只允许单实例；SDK1 用 `broadcast_code`
做白名单，空串表示接受所有非 Hub 设备。

## 2D 激光

```yaml
lidar_2d:
  - name: front
    enable: true
    channel: /lidar/front/scan
    backend: rplidar
    port: /dev/ttyUSB0
    params_file: lidar/slamtec/a1.yaml
```

| 型号 | 参数文件 | 波特率 |
|---|---|---|
| A1 | `a1.yaml` | 115200 |
| A2 / A2M8 | `a2.yaml` | 115200（A2M7/M12 为 256000） |
| A3 | `a3.yaml` | 256000，`scan_mode: Sensitivity` |

用户要加入 `dialout` 组，或跑 `scripts/create_udev_rules.sh` 生成 `/dev/rplidar` 固定设备名。

## IMU 与 GPS

IMU 走 `serial`（默认）、`can` 或 `realsense`；GPS 走 `serial`（NMEA）或 `can`。两者共用串口与 CAN 的
CRTP 基类，新增传输后端不动模块层。

```yaml
imu:
  - name: torso_imu
    enable: true
    channel: [/imu/torso, /imu/torso/raw]
    port: /dev/ttyUSB0
    baudrate: 460800
    fps: 200
gps:
  - name: gps_main
    enable: true
    channel: /gps/fix
    port: /dev/ttyUSB2
    baudrate: 9600
```

`fps` 映射到 `publish_rate_hz`，实际发布频率仍跟随硬件采样。GPS 的协议解析与传输正交：
语句解析由 `GnssParserRegistry` 按 `nmea` / `nmea0183` 创建，加二进制协议只新增 Parser。

## 接一个新设备

1. 选一个已有的采集接口，写驱动类，用 `REGISTER_*_BACKEND` 注册到对应 Registry。
2. 在 `config/<模态>/<vendor>/` 加参数文件，主配置加条目并填 `backend` 与 `params_file`。
3. 加一个冒烟脚本验证通道有数据，再补单测。
4. 更新支持矩阵；把条目从「只有消息层」升到「已实现」时，要同时给出验证命令。

下一章：[仿真指南](../07_autosim/00_guide.md)。
