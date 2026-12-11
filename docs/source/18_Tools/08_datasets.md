# 数据集发布

实现：`autonomy/tools/datasets`，入口：

```bash
/usr/bin/python3 -m autonomy.tools.datasets
```

该工具把磁盘数据按原始时间轴编码为 automsgs 并发布到 autolink。视觉数据可驱动 Atlas，Oxford Spires 可驱动 Argus。

## 支持范围

| `--dataset` | 默认 `--atlas-sensor auto` | 数据布局 | 读取器 |
|-------------|----------------------------|----------|--------|
| `spires` | 不适用 | Oxford Spires LiDAR / IMU / 相机 | `readers/spires.py` |
| `euroc` | `monocular` | EuRoC ASL `mav0/` | `readers/euroc.py` 的 `EurocReader` |
| `tum-rgbd` | `rgbd` | TUM RGB-D `rgb.txt`、`depth.txt` | `readers/tum_rgbd.py` |
| `tum-vi` | `stereo_inertial` | TUM-VI `mav0/` | `readers/euroc.py` 的 `TumViReader` |
| `kitti` | `stereo` | KITTI odometry sequence | `readers/kitti.py` |

能跑哪些序列取决于**本地磁盘上放了哪些**，本文不记录这类状态：`--dataset` 只决定用哪个读取器，
序列是否完整要自己核。缺文件时的表现是启动即报错或中途停止，不会静默跳过。

TartanAir 尚未接入该发布器：当前深度包是 PNG，而已有 Atlas 离线 reader 只接受 float32 NPY，不能宣称可用。

## 通道约定

| 通道 | automsgs 类型 | 用途 |
|------|---------------|------|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | Atlas 主图 |
| `/camera/right/image_raw` | `sensor_msgs/Image` | Atlas 右图 |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Atlas 深度图 |
| `/imu` | `sensor_msgs/Imu` | Atlas/Argus IMU |
| `/points` | `sensor_msgs/PointCloud2` | Spires LiDAR |
| `/gt/odometry` | `nav_msgs/Odometry` | Spires 真值 |
| `/gt/path` | `nav_msgs/Path` | Spires 真值轨迹 |

视觉发布器逐帧交错发布同步图像，并在惯性模式的每个图像时刻前发布截至该时刻的 IMU。Atlas 的同步容差为双目 10 ms、RGB-D 30 ms；不要把左右图分成两个批次发布。

![数据集发布器的三段结构：读取器、时间轴、通道](images/fig_datasets_pipeline.png)

看这张图先确认三件事：左边选的读取器配不配这份目录；中间那一步在惯性模式下有没有把 IMU 排在图像之前；
右边的通道名与 Atlas 或 Argus 订阅的是不是同一套。三段任何一段对不上，现象都是「发布器正常退出、后端没有输出」。

## 参数

`publish` 的参数分四组：选数据、定时钟、改通道、改坐标系。缺省值来自 `autonomy/tools/datasets/cli.py`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--dataset` | 枚举，必填 | 选择读取器 | 与目录布局不符，启动即报缺文件 |
| `--path` | 路径，必填 | 序列根目录 | 指到子目录，读取器找不到索引文件而退出 |
| `--atlas-sensor` | 枚举，视觉数据集有缺省 | 视觉模式：单目、双目、RGB-D、是否含惯性 | 与 Atlas launch 不一致，同步失败、没有位姿 |
| `--rate` | float，`1.0` | 相对数据集时间的播放倍速，`0` 为不限速 | 大于 1 会压订阅队列；`0` 把整段瞬间灌进去 |
| `--start` | int，`0` | 起始帧，按主图计 | 越界时返回 0 帧：命令成功，但什么都没发 |
| `--max-frames` | int，不限 | 最多发布的主图帧数 | 截得太短，看不到回环，验不了闭环 |
| `--loop` | 开关，关 | 循环播放 | 视觉数据集直接拒绝：`--loop is not supported for visual datasets` |
| `--no-image` | 开关，关 | 只发激光与 IMU | 对 Atlas 误开会没有图像输入 |
| `--startup-delay` | float，`1.0` | 播放前等待 autolink 发现 | 调小会丢开头几帧；它替代不了确认 Atlas 已启动 |
| `--shutdown-delay` | float，`0.5` | 退出前排空消息 | 调小会丢掉最后几帧 |
| `--node-name` | str，`dataset_publisher` | autolink 节点名 | 两路并发回放时无法按节点名区分来源 |
| `--imu-topic` 等五个通道参数 | str，见通道约定 | 覆写通道名 | 后端订阅的名字对不上，数据到了没人收 |
| `--imu-frame` 等五个坐标系参数 | str，`imu_link`、`lidar_link`、`camera_link`、`camera_right`、`camera_depth` | 写进消息的 `frame_id` | 与 TF 树不一致时变换查不到，点云与位姿对不上 |

`--start` 越界不报错这一点最容易被忽略：命令返回 0、进程正常退出，看起来像跑过了，其实一帧没发。
冒烟测试用 `--start 0 --max-frames 100`，先确认后端有输出，再放整段。

## 宿主机挂载

`run_autonomy.py` 将数据集根挂到容器 `/data`。修改挂载后必须重建容器：

```bash
export AUTONOMY_DATASETS=/path/to/datasets
AUTONOMY_FORCE_RECREATE=1 python3 docker/run_autonomy.py
```

语法为 `HOST` 或 `HOST:CONTAINER[:MODE]`，CLI `--datasets` 优先于环境变量。

## 容器公共环境

```bash
docker exec -it SpaceHero /bin/bash
cd /workspace/autonomy/src/autonomy

export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export LD_LIBRARY_PATH="/workspace/autonomy/install/autonomy/lib:/workspace/autonomy/build/autonomy/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/workspace/autonomy/src/autonomy:/workspace/autonomy/build/autonomy/python:/workspace/autonomy/install/autonomy/python:/workspace/autonomy/install/autonomy/lib/python:${PYTHONPATH:-}"
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
```

Isaac 镜像使用 `/usr/bin/python3`，不要依赖交互 shell 的 `python` alias。

## Atlas 三终端工作流

顺序必须是 Atlas → 数据发布器 → autoviz。Atlas 启动时要加载词表；若先播放，开头图像不会被补发。发布器默认 `--startup-delay 1.0`，但它不能替代确认 Atlas 已出现 `AtlasNode started` 日志。

### 终端 A：启动 Atlas profile

| 数据/模式 | launch |
|-----------|--------|
| EuRoC 单目 | `localization_atlas.launch` |
| EuRoC 双目 | `localization_atlas_euroc_stereo.launch` |
| EuRoC 单目惯性 | `localization_atlas_euroc_mono_inertial.launch` |
| EuRoC 双目惯性 | `localization_atlas_euroc_stereo_inertial.launch` |
| TUM RGB-D Freiburg1 | `localization_atlas_tum_rgbd.launch` |
| TUM-VI 双目惯性 | `localization_atlas_tum_vi_stereo_inertial.launch`；数据完整后使用 |
| KITTI odometry 00–02 | `localization_atlas_kitti_stereo.launch` |

例如：

```bash
autolink launch start localization_atlas_euroc_stereo_inertial.launch
```

### 终端 B：发布数据

发布前可先用 `info` 验证数据目录；该命令只输出 JSON，不发布通道：

```bash
/usr/bin/python3 -m autonomy.tools.datasets info \
  --dataset euroc \
  --path /data/slam/EuRoC/data/MH_01_easy \
  --atlas-sensor stereo_inertial
```

下面每条命令均可直接复制；注释中的 launch 必须先在终端 A 启动。

EuRoC 四种模式：

```bash
# 单目：localization_atlas.launch
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset euroc \
  --path /data/slam/EuRoC/data/MH_01_easy \
  --atlas-sensor monocular \
  --rate 1.0

# 双目：localization_atlas_euroc_stereo.launch
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset euroc \
  --path /data/slam/EuRoC/data/MH_01_easy \
  --atlas-sensor stereo \
  --rate 1.0

# 单目惯性：localization_atlas_euroc_mono_inertial.launch
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset euroc \
  --path /data/slam/EuRoC/data/MH_01_easy \
  --atlas-sensor monocular_inertial \
  --rate 1.0

# 双目惯性：localization_atlas_euroc_stereo_inertial.launch
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset euroc \
  --path /data/slam/EuRoC/data/MH_01_easy \
  --atlas-sensor stereo_inertial \
  --rate 1.0
```

TUM RGB-D：

```bash
# localization_atlas_tum_rgbd.launch
mkdir -p /tmp/atlas_tum_rgbd
tar -xzf /data/slam/TUM/rgbd_dataset_freiburg1_desk.tgz \
  -C /tmp/atlas_tum_rgbd

/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset tum-rgbd \
  --path /tmp/atlas_tum_rgbd/rgbd_dataset_freiburg1_desk \
  --atlas-sensor rgbd \
  --rate 1.0
```

当前 `/data` 按只读方式挂载，不能直接解压到 `/data/slam/TUM`；也可以在宿主机先解压，再重新挂载数据目录。

TUM-VI 双目惯性：

```bash
# localization_atlas_tum_vi_stereo_inertial.launch
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset tum-vi \
  --path /data/slam/TUM-VI/dataset-room1_512_16 \
  --atlas-sensor stereo_inertial \
  --rate 1.0
```

当前机器上的 TUM-VI 下载分片不完整。命令格式有效，但实际运行前必须准备包含完整 `mav0/` 的序列目录。

KITTI 双目：

```bash
# localization_atlas_kitti_stereo.launch
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset kitti \
  --path /data/slam/kitti/odometry/sequences/00 \
  --atlas-sensor stereo \
  --rate 1.0
```

快速冒烟测试可在任一 `publish` 命令末尾追加 `--start 0 --max-frames 100`；完整参数使用 `/usr/bin/python3 -m autonomy.tools.datasets publish --help` 查看。

`--start` 和 `--max-frames` 按主图帧计数；`--rate 1.0` 表示数据集实时速率，`0` 表示尽快发布。Atlas 实时链路建议使用 `1.0`，避免订阅队列被瞬时淹没。视觉数据明确不支持 `--loop`；重新播放前应重启 Atlas，避免时间戳回绕污染状态。

### 终端 C：autoviz

```bash
cd /workspace/autonomy
./build/autonomy/bin/autoviz \
  --config src/autonomy/autoviz/config/atlas.autoviz
```

该预设以 `map` 为 Fixed Frame，显示：

- `/camera/rgb/image_raw`
- `/atlas/odometry`
- `/atlas/trajectory`
- `/atlas/map_points`
- `/tf` 中由 Atlas 发布的动态 `map → odom`

完整树为 `map → odom → base_link → camera_link`。底盘里程计需在 `/tf` 提供 `odom → base_link`，平台标定需在 `/tf_static` 提供 `base_link → camera_link`；Atlas 用这两项和视觉 `T_map_camera` 计算 `map → odom`。数据集工具本身不伪造底盘 TF，缺少链路时 Atlas 会跳过 TF，但其他 SLAM 输出仍正常。

```bash
autolink channel echo --once /tf
autolink channel echo --once /tf_static
```

停止：先等待发布器结束或按 `Ctrl-C`，再执行：

```bash
autolink launch stop localization_atlas_euroc_stereo_inertial.launch
```

## Oxford Spires / Argus

终端 A：

```bash
autolink launch start localization_argus.launch
```

终端 B：

```bash
/usr/bin/python3 -m autonomy.tools.datasets publish \
  --dataset spires \
  --path /data/Oxford/sequences/2024-03-12-keble-college-02 \
  --rate 1.0 \
  --no-image
```

autoviz：

```bash
cd /workspace/autonomy
./build/autonomy/bin/autoviz \
  --config src/autonomy/autoviz/config/argus.autoviz
```

Spires 默认发布图像和真值；`--no-image` 或 `--no-gt` 可关闭。Argus 是纯 LIO，图像不参与估计。真值只取 `processed/trajectory/gt-tum.txt`；VILENS、HBA 轨迹是估计参考，即使命名为 `gt.tum` 也不会写入 `/gt`。

## 排查

| 现象 | 检查 |
|------|------|
| 发布器启动但 Atlas 无输出 | `--atlas-sensor` 与 launch 是否一致；先确认 Atlas 已启动，再发布 |
| 双目/RGB-D 静默 | 检查右图/深度通道以及时间差；`autolink --wait 3 channel list -v` |
| VIO 不稳定 | IMU CSV、时间单调性及 YAML 相机—IMU 外参 |
| autoviz 只有图像 | 地图初始化需要若干帧；检查 `/atlas/odometry` 是否已有频率 |
| 播放过快或丢帧 | 使用 `--rate 1.0`，不要对视觉数据使用 `--rate 0` |
| 再次播放后时间异常 | 停止并重启 Atlas；视觉发布器不允许 `--loop` |
| TUM-VI 无法打开 | 当前 `/data/slam/TUM-VI` 是不完整分片，不是 reader 问题 |
| TartanAir 无法选择 | 当前未接入 `--dataset`，深度格式仍待适配 |

`info` 子命令只检查数据布局和帧数，不发布通道。

## 小结

数据集发布只做一件事：把磁盘上的序列按原始时间戳灌进通道，供本地化后端回放。三个坑写在上表
里——`--rate` 用 1.0、视觉数据不要 `--loop`、当前 `TUM-VI` 是不完整分片。`info` 只验布局与
帧数，不发布任何通道。

## 延伸阅读

- 后端怎么消费这些数据：[定位快速开始](../06_Localization/02_quickstart.md)
- 容器的环境要求：[Docker 运行时](../04_Running/05_docker_runtime.md)
- 录制格式本身：[录制与回放](04_rosbag.md)

参见 [06 Localization](../06_Localization/02_quickstart.md) 和 [04 Running · Docker](../04_Running/05_docker_runtime.md)。

接下来读：[周边包入口](09_ecosystem.md)。
