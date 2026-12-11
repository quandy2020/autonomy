# 录制与回放

本栈有自己的录制格式与命令行，不依赖外部录制工具。录制文件由 `autolink recorder` 生成，
格式定义在 `autolink/proto/record.proto`。本页说明文件结构、真实命令行参数、磁盘开销，
以及异常退出后如何恢复。

## 问题与适用场景

复现一个现场问题需要「所有通道、原始时间戳、可重复回放」。这三件事各有代价：全通道录制
很快吃满磁盘，原始时间戳要求不做时间重排，可重复回放要求有完整索引。格式设计围绕这三点
取舍：chunk 让写入可以批量落盘，segment 让文件不会无限增长，索引单独写则省掉了边写边维护
的复杂度——代价是异常退出时索引缺失，需要显式恢复。

| 场景 | 结论 | 理由 |
|---|---|---|
| 复现现场故障 | 全通道录制 | 事后才能知道哪个通道有用 |
| 长时间观察 | 通道白名单 | 全量几小时就是几十 GB |
| 离线调算法 | 回放 + 倍速 | 反复重放同一段 |
| 分段归档 | `-i` 或 `-m` | 按时间或体积切段 |
| 硬实时数据采集 | 不适合 | 录制走磁盘，不能保证时延 |

## 文件结构

![录制文件的分段布局：一个 segment 的内部结构](images/fig_record_layout.png)

一个文件就是一个 segment，内部依次是：

| 段 | 内容 | 写入时机 |
|---|---|---|
| `Header` | 版本、压缩方式、chunk/segment 参数、统计量 | 创建时写一次，关闭时回填 |
| `Channel × K` | 每个通道的名字与消息类型 | 首次出现新通道时追加 |
| `Chunk 0..N` | 一批消息的容器 | 达到时间或体积阈值切一个 |
| `Index` | 消息与 chunk 的位置索引 | 正常关闭时写 |
| `ChunkHeaderCache` / `ChannelCache` | 便于快速打开的缓存 | 随索引一起写 |

`Header` 里有两个关键字段：`is_complete` 与 `index_position`。前者在创建时被设为 `false`，
只有正常关闭才会置真；后者指向索引的偏移。异常退出时两者都不对，这就是 `recover` 要修的
东西——它扫描 chunk 重建索引，并把 `is_complete` 补上。

版本与压缩方式在编译期固定（`header_builder.hpp`）：

| 常量 | 值 |
|---|---|
| `MAJOR_VERSION_` / `MINOR_VERSION_` | 1 / 0 |
| `COMPRESS_TYPE_` | `COMPRESS_NONE` |
| `CHUNK_INTERVAL_` | 20 s |
| `CHUNK_RAW_SIZE_` | 16 MB |
| `SEGMENT_INTERVAL_` | 60 s |
| `SEGMENT_RAW_SIZE_` | 2048 MB |

压缩方式是 `NONE`，这一项对磁盘规划影响最大：负载多少字节，文件就长多少字节，没有折扣。
`chunk` 的两个阈值是「谁先到切谁」的关系：

$$
\text{close\_chunk}\iff \bigl(t-t_{\text{open}}\ge 20\ \text{s}\bigr)\ \vee\ \bigl(\text{raw}\ge 16\ \text{MB}\bigr)
$$

高带宽通道（点云）几乎总是撞体积上限，低带宽通道（激光）则撞时间上限。这解释了为什么同样
是 20 s 的 chunk，点云录制里每个 chunk 里的消息数少得多。

## 磁盘开销

按仓库里实际的消息大小估算：2D 激光 360 束约 1.4 KB，单路图像按 320 KB，3D 点云 10 万点
按 1.6 MB。三种典型组合的写入速率与一段 2 GB 能录多久：

| 通道组合 | 速率 | 2 GB 可录时长 |
|---|---|---|
| 仅 2D 激光（15 Hz） | 0.02 MB/s | 约 27 小时 |
| 激光 + 2 路相机（10 Hz） | 6.4 MB/s | 约 5 分钟 |
| 3D 激光（10 Hz） | 16 MB/s | 约 2 分钟 |

$$
T_{2\text{GB}}=\frac{2048\ \text{MB}}{\sum_i f_i\cdot s_i}
$$

$f_i$ 与 $s_i$ 是第 $i$ 个通道的频率与单帧字节数。上表说明一件事：**带点云或相机的录制必须
提前定分段策略**，否则两分钟后就进入切段，文件数量迅速增长。

## 命令行

录制（`autolink recorder record`）：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-o, --output` | string，空 | 输出文件 | 留空时用当前目录 + 时间戳命名，容易找不到 |
| `-a, --all` | flag，false | 录全部通道 | 与 `-c` 二选一，必须给其一 |
| `-c, --white-channel` | 可重复的 string，空 | 白名单：只录这些 | 与 `-a` 都不给时命令直接失败 |
| `-k, --black-channel` | 可重复的 string，空 | 黑名单：排除这些 | 它是排除而不是类型过滤，容易记反 |
| `-i, --segment-interval` | int，-1（不分段） | 分段间隔，秒 | 写入 `segment_interval` 时换算成纳秒 |
| `-m, --segment-size` | int，-1（不分段） | 分段大小，MB | 写入 `segment_raw_size`，单位是字节 |

`-c` 与 `-a` 必须给一个，否则命令直接失败并提示
`MUST specify channels option (-c) or all channels option (-a)`。`-k` 是**排除**而不是类型过滤，
这一点容易记反。

其它四个子命令：

| 子命令 | 关键参数 | 用途 |
|---|---|---|
| `info` | `file`（必填） | 打印版本、通道、起止时间、消息数 |
| `play` | `-f` 文件、`-r` 倍速、`-b`/`-e` 起止时间、`-s` 起始偏移、`-d` 延迟、`-p` 预载、`-c`/`-k` 通道筛选 | 回放 |
| `split` | `-f`、`-o`、`-b`/`-e`、`-c`/`-k` | 按时间或通道切出新文件 |
| `recover` | `-f` | 修复索引 |

回放参数里有三个容易混淆的时间概念：`-b/-e` 是录制文件里的绝对时间点，`-s` 是相对文件开头的
偏移秒数，`-d` 是开始回放前的等待。用 `-s` 做「跳过前 N 秒」比算绝对时间方便。

## Python 侧的 rosbag 工具

`autolink recorder` 处理 `.record`；要读 ROS1 `.bag`、做类型映射或统计，用另一个入口：

```bash
python3 -m autonomy.tools.rosbag --help
python3 -m autonomy.tools.rosbag info run.bag
python3 -m autonomy.tools.rosbag convert run.bag -o run.record
```

八个子命令分别是 `convert`、`info`、`list-types`、`dump`、`sample`、`stats`、`tf-stats`、
`extract-trajectory`。用途见 [工具概览](01_overview.md) 的对照图。

:::{note}
**入口是包，不是 `cli.py`。** `python3 autonomy/tools/rosbag/cli.py` 不会打印任何东西——那个
文件只有类与参数定义，入口在 `__main__.py`。用 `-m autonomy.tools.rosbag` 调用。
:::

## 使用指南

最小可用的录制与检查：

```bash
autolink recorder record -a -o field.record
autolink recorder info field.record
```

只录关键通道并按时长分段，适合长时间观察：

```bash
autolink recorder record -c /scan -c /odom -c /plan -i 120 -o nav.record
```

带点云的录制按体积分段，避免单个文件过大：

```bash
autolink recorder record -c /points -c /tf -m 512 -o cloud.record
```

回放某一段并加速，用于快速定位：

```bash
autolink recorder play -f field.record -s 60 -r 3.0
```

进程被 kill 或掉电后，先恢复再读：

```bash
autolink recorder recover -f field.record
autolink recorder info field.record
```

排查录制为空时，先确认通道名对得上：

```bash
autolink channel list
autolink channel hz /scan
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 命令报必须指定通道 | 既没 `-a` 也没 `-c` | 补 `-a` 或 `-c` |
| 文件很小但时间很长 | 通道名写错，实际没录到数据 | 用 `channel list` 核对 |
| `info` 打不开 | 异常退出导致索引缺失 | 先跑 `recover` |
| 回放时间戳重复 | 外部格式转纳秒时用了浮点 | 全程用整数纳秒 |
| 回放速度不对 | `-r` 与 `-s`/`-d` 混用理解错 | `-r` 只改播放速率 |
| 磁盘两分钟就满 | 带点云全量录制 | 加 `-m` 分段，或用 `-c` 限定通道 |
| 分段文件过多 | `-i` 设得过小 | 提高到 120 s 以上 |

## 小结

录制格式是「头 + 通道表 + chunk + 末尾索引」，索引缺失是异常退出的唯一后果，用 `recover`
补回。无压缩意味着磁盘速率等于负载字节率，带点云两分钟就是 2 GB，分段策略必须提前定。
命令行里 `-c` 是白名单、`-k` 是黑名单，`-a` 与 `-c` 至少要给一个。

## 延伸阅读

- 数据集的录制与发布：[数据集](08_datasets.md)
- 通道的语义与订阅关系：[通道](../03_Communication/03_channel.md)
- 录制文件如何被可视化：[autoviz 使用](../13_Visualization/08_autoviz.md)

接下来读：[系统监控](05_monitor.md)。
