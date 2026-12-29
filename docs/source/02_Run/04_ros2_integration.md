# ROS 2 集成

本栈不依赖 ROS 2 运行。需要对接时有三条路：离线转换、跨主机 RTPS、运行期桥接。桥接适合放在系统边界，不适合放在控制回路里。

## 三条路径

![三种集成方式的分岔：离线转换、桥接进程、直接链接](images/fig_ros_paths.png)

| 需求 | 选哪条路 | 代价 |
|---|---|---|
| 用公开数据集验证 SLAM | 离线转换 | 无运行期代价 |
| 多台机器协同 | 跨主机 RTPS | 编译开启 FastDDS |
| 对接现成 ROS 节点 | 运行期桥接 | 两套运行时 |
| 只想看数据 | 用 autoviz | 零额外 |

离线转换：

```bash
python3 -m autonomy.tools.rosbag convert scene.bag \
  --preset backpack_2d
python3 -m autonomy.tools.rosbag info scene.record
```

跨主机 RTPS 默认不开：

```bash
cmake -S . -B build/release \
  -DAUTOLINK_ENABLE_FASTDDS=ON
```

| 变量 | 默认 | 作用 |
|---|---|---|
| `AUTOLINK_DOMAIN_ID` | 80 | 域号，两端必须一致 |
| `AUTOLINK_IP` | 127.0.0.1 | 参与发现的地址 |
| `AUTOLINK_TOPOLOGY_BACKEND` | 本地文件 | 选 `rtps` 时走 DDS 发现 |

选 `rtps` 但没开 FastDDS 时，会报 `AUTOLINK_TOPOLOGY_BACKEND=rtps requires ...`。同机不要为了统一而全员走 RTPS。

## bag 转换

![rosbag 工具的八个子命令：转换与检查各占一半](images/fig_bag_convert.png)

| 子命令 | 作用 |
|---|---|
| `convert` | ROS1 `.bag` → `.record` |
| `info` | 打印通道、类型、条数 |
| `dump` / `sample` | 打印消息 |
| `stats` / `tf-stats` | 体积与 TF 统计 |
| `extract-trajectory` | 抽轨迹 |
| `list-types` | 列出已映射类型 |

| 预设 | 内容 |
|---|---|
| `backpack_2d` | `imu` + `horizontal_laser_2d`，后者重映射为 `echoes_1` |
| `vbr` | MV / Ouster 点云 + IMU |
| `hilti` | Hilti 场景 |

三处默认差异：通道名去掉前导斜杠；压缩方式是 `lz4`；未知类型报错。要保留斜杠加 `--leading-slash`，确认可丢时加 `--skip-unsupported`。

```bash
python3 -m autonomy.tools.rosbag convert scene.bag \
  --start-offset-sec 120 --duration-sec 60 \
  --max-messages 5000
```

需要 ROS 工具时：

```bash
export AUTONOMY_SETUP_ROS=1
source scripts/setup_environment.bash
```

这只在 source 那一刻生效。不设它不影响运行期功能。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--preset` | str，无 | 用现成话题白名单 | 不指定时容易撞未知类型 |
| `--topics` | list[str]，无 | 话题白名单 | 漏了关键话题则数据不全 |
| `--topic-remap` | list[str]，无 | 话题重映射 | 下游订阅名对不上 |
| `--leading-slash` | flag，关 | 保留 `/` 前缀 | 打开后 autolink 侧订阅不到 |
| `--compress` | choices，`lz4` | 写入压缩方式 | 回放自动识别 |
| `--skip-unsupported` | flag，关 | 跳过无 proto 的类型 | 打开时静默丢数据 |
| `--max-messages` | int，无 | 只转前 N 条 | 无 |
| `AUTOLINK_ENABLE_FASTDDS` | CMake BOOL，关 | 编译期开关 | 未开时选不到 RTPS |
| `AUTOLINK_DOMAIN_ID` | uint32，80 | RTPS 域号 | 两端不一致时互相发现不到 |

## 转换后回放

```bash
python3 -m autonomy.tools.rosbag info scene.bag
python3 -m autonomy.tools.rosbag list-types
python3 -m autonomy.tools.rosbag convert scene.bag \
  --preset backpack_2d -o scene.record
autolink recorder info scene.record
autolink launch start replay.launch
autolink channel hz /echoes_1
autolink channel hz /imu
```

回放后通道有数据且频率接近原始 bag，即转换成功。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 转换报未知类型 | 该 ROS 类型无 proto | 先 `list-types`，确认可丢再 `--skip-unsupported` |
| 回放后下游收不到 | 通道名带了 `/` | 去掉 `--leading-slash` |
| 话题名对不上 | 缺重映射 | 用预设或 `--topic-remap` |
| 跨主机收不到数据 | RTPS 未编译或域号不同 | 检查构建开关与 `AUTOLINK_DOMAIN_ID` |
| 报 `rtps requires ...` | 选了 rtps 但没开 FastDDS | 重编，或改回本地拓扑 |
| 控制延迟升高 | 把桥接放进了热路径 | 移出控制回路 |
| source ROS 后编不过 | 库路径里出现 ROS 的第三方版本 | 新开 shell，不 source ROS |

下一步：[运行验证](05_verification.md)。
