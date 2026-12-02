# rosbag

ROS1 `.bag` 与 autolink `.record` 工具，对应 Apollo `modules/tools/rosbag`：转换、dump、抽通道、统计、抽轨迹。

## 依赖

`rosbags` 需要 Python ≥ 3.8。本机 `python3` 若指向 Anaconda 3.7，改用 `/usr/bin/python3.12`。Ubuntu 的系统 Python 受 PEP 668 保护，加 `--break-system-packages` 装到用户目录。

宿主机：

```bash
cd /home/quandy/workspace/github/autonomy/src/autonomy
/usr/bin/python3.12 -m pip install --user --break-system-packages \
  -r autonomy/tools/rosbag/requirements.txt
export PYTHONPATH="${PWD}:${PYTHONPATH:-}"
/usr/bin/python3.12 -m autonomy.tools.rosbag --help
```

SpaceHero 容器内 Isaac 的 `python` 是 Kit 包装器，用系统解释器。cwd 为 `/workspace/autonomy/src/autonomy`：

```bash
cd /workspace/autonomy/src/autonomy
/usr/bin/python3 -m pip install -r autonomy/tools/rosbag/requirements.txt
```

当前目录若是 `/workspace/autonomy/src`，路径多一层：`autonomy/autonomy/tools/rosbag/requirements.txt`。

## 用法

在仓库根（`/workspace/autonomy/src/autonomy`）下执行。无子命令时，参数按 `convert` 处理（兼容旧调用）。

```bash
cd /workspace/autonomy/src/autonomy
export PYTHONPATH="${PWD}:${PYTHONPATH:-}"

# bag → record
python -m autonomy.tools.rosbag convert input.bag -o ./data/records --backpack-2d
python -m autonomy.tools.rosbag input.bag -o ./data/records --backpack-2d
python -m autonomy.tools.rosbag list-types
python -m autonomy.tools.rosbag info input.bag
python -m autonomy.tools.rosbag info output.record

# record 工具（Apollo dump / sample / stats / tf / trajectory）
python -m autonomy.tools.rosbag dump output.record ./dump_dir --topic /echoes_1
python -m autonomy.tools.rosbag sample output.record slim.record --topics /echoes_1 /imu
python -m autonomy.tools.rosbag stats output.record
python -m autonomy.tools.rosbag tf-stats output.record
python -m autonomy.tools.rosbag extract-trajectory output.record --topic /tracked_pose -o poses.txt
```

预设见 `presets/`：

| 预设 | 用途 |
|------|------|
| `backpack_2d` | 2D 激光 + IMU |
| `vbr` | VBR / MV 数据集：`/ouster/points` + `/imu/data`（保留 leading `/`） |
| `hilti` | HILTI：`/hesai/pandar` → `/points`、`/alphasense/imu` → `/imu`，保留 `/tf_static` |

## 模块

| 文件 | 类 | 作用 |
|------|-----|------|
| `cli.py` | `run_main` | 子命令分发 |
| `bag_convert_cli.py` | `BagConvertCli` | `convert` |
| `dump_record.py` | `DumpRecord` | record → `.pb.txt` |
| `sample_record.py` | `SampleRecord` | 按 channel 裁剪 record |
| `channel_size_stats.py` | `ChannelSizeStats` | 条数 / 平均大小 |
| `tf_stats.py` | `TfStats` | TF `parent=>child` 计数 |
| `extract_trajectory.py` | `ExtractTrajectory` | PoseStamped / Odometry 轨迹 |
| `record_reader.py` | `RecordReader` | 读 `.record` |
| `record_writer.py` | `RecordWriter` | 写 `.record` |
| `bag_converter.py` | `BagConverter` | bag → record |
| `ros_converter.py` | `RosConverter` | ROS msg → automsgs proto |
| `proto_registry.py` | `ProtoRegistry` | proto 生成与类型表 |
| `preset_store.py` | `PresetStore` | JSON 预设 |

## Python API

```python
from pathlib import Path
from autonomy.tools.rosbag import BagConverter, PresetStore, RecordReader

preset = PresetStore().load_preset("vbr")
total, counts = BagConverter().convert_bag(
    Path("input.bag"), Path("output.record"),
    use_leading_slash=bool(preset.leading_slash),
    topic_filter=preset.topics,
    topic_remap=preset.topic_remap,
    skip_unsupported=bool(preset.skip_unsupported),
    compress="lz4",
)

with RecordReader(Path("output.record")) as reader:
    for msg in reader.read_messages():
        print(msg.channel_name, msg.data_type, msg.timestamp)
```
