# 快速开始

目标：用默认后端（Cartographer 2D）把定位跑起来，并确认位姿在输出。全程三条命令。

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

| 参数 | 作用 | 缺失后果 |
|---|---|---|
| 模式 | 选择后端 | 默认已是 cartographer，可省略 |
| 配置目录 | Lua 配置文件所在目录 | 找不到配置，启动失败 |
| 配置文件名 | 具体场景配置 | 启动失败 |
| 默认话题 | 使用约定的话题名 | 收不到激光数据 |
| 状态文件 | 建图结果保存位置与加载来源 | 不保存地图 |

`data/maps` 必须存在：状态文件的父目录不存在时，保存会失败。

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

## 失败对照

| 现象 | 原因 | 处理 |
|---|---|---|
| 找不到 Lua 文件 | 配置目录或文件名错 | 用绝对路径排除 |
| 启动后无位姿 | 未收到激光或 IMU | 检查话题名与驱动 |
| 位姿乱跳 | 外参或时间戳不一致 | 核对静态变换与时钟 |
| 保存失败 | 目录不存在或无权限 | 建目录、检查权限 |
| 纯定位报无地图 | 状态文件路径错 | 核对文件是否存在 |

## 与整栈一起跑

整栈启动文件已经包含定位进程，参数写在启动项里。单独启动用于调试；整栈运行时不要再
单独启动一次，否则会出现两个位姿写者。

## 小结

快速开始只需记住五个参数与三条验证命令。建图与纯定位共用同一套配置，差别只在是否
加载状态文件。

## 延伸阅读

- 参数细节：使用指南
- 原理：数学原理
- Cartographer 专题：Cartographer
