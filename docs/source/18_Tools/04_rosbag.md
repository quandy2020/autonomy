# 4. rosbag

ROS1 `.bag` → autolink `.record`，以及 Apollo 风格的 record dump / sample / 统计 / 轨迹抽取。

**什么时候用：** 手里是 ROS1 `.bag`，要在 autolink `recorder play` 或 Cartographer 示例里回放；或已经有 `.record`，要看通道、裁剪、抽位姿。

### 用法

在 **`src/autonomy` 根**（容器 `/workspace/autonomy/src/autonomy`）或已设 `PYTHONPATH` 的环境。Isaac 用 `/usr/bin/python3`，不要用 Kit 的 `python`。无子命令时按 `convert` 处理。

```bash
cd /workspace/autonomy/src/autonomy
export PYTHONPATH="${PWD}:${PYTHONPATH:-}"
/usr/bin/python3 -m autonomy.tools.rosbag convert input.bag -o ./data/records --backpack-2d
/usr/bin/python3 -m autonomy.tools.rosbag list-types
/usr/bin/python3 -m autonomy.tools.rosbag info input.bag
/usr/bin/python3 -m autonomy.tools.rosbag info output.record
/usr/bin/python3 -m autonomy.tools.rosbag dump output.record ./dump --topic /imu
/usr/bin/python3 -m autonomy.tools.rosbag sample output.record slim.record --topics /echoes_1 /imu
/usr/bin/python3 -m autonomy.tools.rosbag stats output.record
/usr/bin/python3 -m autonomy.tools.rosbag tf-stats output.record
/usr/bin/python3 -m autonomy.tools.rosbag extract-trajectory output.record -o poses.txt
```

### 预设

| 预设 | 用途 |
|------|------|
| `--backpack-2d` | 2D 激光 + IMU（Cartographer 示例） |
| `--vbr` | `/ouster/points` + `/imu/data`（保留 leading `/`） |

| 参数 | 含义 |
|------|------|
| `-o` | `convert` 输出路径 |
| `--duration-sec` | 截取时长 |
| `--compress` | chunk 压缩：`lz4`（默认）、`bz2`、`none`。旧的未压缩 record 仍可播放 |

### 依赖

宿主机（不要用 Anaconda 3.7）：

```bash
cd /home/quandy/workspace/github/autonomy/src/autonomy
/usr/bin/python3.12 -m pip install --user --break-system-packages \
  -r autonomy/tools/rosbag/requirements.txt
```

SpaceHero 容器：

```bash
cd /workspace/autonomy/src/autonomy
/usr/bin/python3 -m pip install -r autonomy/tools/rosbag/requirements.txt
```

当前目录若是 `/workspace/autonomy/src`，改为 `-r autonomy/autonomy/tools/rosbag/requirements.txt`。

源码目录：`autonomy/autonomy/tools/rosbag/`（模块名 `autonomy.tools.rosbag`）。

### 常见坑

| 现象 | 说明 |
|------|------|
| No module named autonomy.tools | 未在 src/autonomy 根或未安装 editable |
| 播 record 无激光 | 话题名与 preset 不一致；用 `info` 对 bag / record |

Cartographer：[Localization · Cartographer](../06_Localization/07_cartographer/guide.md)。
