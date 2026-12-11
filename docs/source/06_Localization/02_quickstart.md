# 快速开始

目标：用默认后端（Cartographer 2D）把定位跑起来，并确认位姿在输出。全程三条命令。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 已编译出 `autonomy.localization` | 本页三条命令都调它 |
| `data/maps` 目录存在 | 父目录不存在时不报错也不生成文件，日志仍打印 saved |
| Lua 配置目录可读 | 目录或文件名写错时启动即失败 |

![三步：备目录与产物、启动、用通道验证；底部是五个参数](images/fig_loc_quickstart.png)

## 启动

```bash
export PATH="$PWD/build/release/bin:$PATH"
mkdir -p data/maps
autonomy.localization \
  --localization_mode=cartographer \
  --configuration_directory=autonomy/localization/conf/cartographer \
  --configuration_basename=autosim_2d.lua \
  --start_trajectory_with_default_topics=true \
  --save_state_filename=data/maps/cartographer.pbstream
```

五个参数的含义：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--localization_mode` | string，`cartographer` | 选后端（3 个取值）：`cartographer` / `atlas` / `argus` | 写错只会打一条 `Unknown localization backend` 警告并回落 `cartographer`，不会启动失败 |
| `--configuration_directory` | string，空 | Lua 配置文件所在目录 | 指错目录时启动即失败 |
| `--configuration_basename` | string，空 | 具体场景配置文件名 | 同上 |
| `--start_trajectory_with_default_topics` | bool，false | 用约定的通道名自动起轨迹 | 关掉且不手动喂数据时收不到激光 |
| `--save_state_filename` | string，空 | 建图结果保存位置，也是下次加载的来源 | 留空则不落盘，重启后地图丢失 |

`data/maps` 必须存在，而且这一步完成时没有任何报错提示：

| 现象 | 原因 |
|---|---|
| 日志打印 `saved Cartographer state to ...`，但目录里没有文件 | 父目录不存在，写入失败被丢弃 |

原因在两层的接缝：`ProtoStreamWriter::Close` 返回写入是否成功，而
`CartographerNode::SerializeState` 的返回类型是 `void`，信息在这里断开。
上下游都没错，只是日志不可信；验证只能用 `ls -lh`。

## 验证

```bash
autolink channel list | grep -i odom
autolink channel hz <位姿通道名>
autolink channel echo <位姿通道名> | head -20
```

三条判据：通道存在、频率与配置一致、静止时数值稳定（厘米与零点几度以内）。

## 保住地图

建图完成后状态文件落在 `--save_state_filename` 指定的路径。它是纯定位的唯一输入，必须
妥善保存：

```bash
ls -lh data/maps/cartographer.pbstream
```

文件大小为几十 MB 到数百 MB，取决于环境规模与累积轨迹长度。

## 纯定位

已有地图时，用同一份配置加上加载参数：

```bash
autonomy.localization \
  --localization_mode=cartographer \
  --configuration_directory=autonomy/localization/conf/cartographer \
  --configuration_basename=backpack_2d_localization.lua \
  --load_state_filename=data/maps/cartographer.pbstream
```

纯定位与建图的区别只有一处：地图固定，位姿在固定地图上求解。其余参数一致。

## 期望日志

| 顺序 | 日志内容 | 含义 |
|---|---|---|
| 1 | 解析参数并打印配置路径 | 配置已定位 |
| 2 | 加载 Lua 配置 | 场景参数生效 |
| 3 | 加载状态文件（纯定位） | 地图就绪 |
| 4 | 开始轨迹 | 进入估计 |
| 5 | 首个位姿 | 输出可用 |

第 5 条之前没有位姿是正常的：需要收到足够观测才能给出第一帧解。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 找不到 Lua 文件 | 配置目录或文件名错 | 用绝对路径排除 |
| 启动后无位姿 | 未收到激光或 IMU | 检查通道名与驱动 |
| 位姿乱跳 | 外参或时间戳不一致 | 核对静态变换与时钟 |
| 保存失败 | 目录不存在或无权限；日志不报错 | 先 `mkdir -p`，再用 `ls -lh` 确认文件存在 |
| 纯定位报无地图 | 状态文件路径错 | 核对文件是否存在 |

## 与整栈一起跑

整栈启动文件已经包含定位进程，参数写在启动项里。单独启动用于调试；整栈运行时不要再
单独启动一次，否则会出现两个位姿写者。

## 小结

快速开始只需记住五个参数与三条验证命令。建图与纯定位共用同一套配置，差别只在是否
加载状态文件。

## 延伸阅读

- 参数细节：[使用指南](04_usage.md)
- 原理：[数学原理](03_math.md)
- Cartographer 专题： [Cartographer](07_cartographer/guide.md)
