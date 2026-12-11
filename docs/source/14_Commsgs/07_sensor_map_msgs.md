# 传感器与地图消息

这一组承载「世界长什么样」：传感器观测与地图表示。它是定位与规划的主要输入。本页补上三个
最容易出错的细节：占据栅格到底在哪一组、栅格的几何怎么换算、以及 `-1` 在线上占几个字节。

![栅格几何、线上编码与四个分组的归属](images/fig_map_grid_wire.png)

左图是同一张栅格地图的两种视角：几何（`resolution` / `origin` / `width` / `height`）与数值
（packed `sint32`）。右侧是四个分组的归属——第一行就点出 `OccupancyGrid` 在 `map_msgs`。

## 四个分组

| 分组 | 文件数 | 内容 |
|---|---|---|
| `sensor_msgs` | 28 | 相机、激光、点云、IMU、电源与状态 |
| `map_msgs` | 11 | 占据栅格、栅格地图、八叉树、投影地图 |
| `nav_msgs` | 10 | 代价地图、路径、里程计、航线、限速 |
| `vision_msgs` | 22 | 检测、分割、分类、关键点 |

四组合计 71 个文件。全套消息共 24 个分组，这四组约占三分之一。

## 传感器消息

| 消息 | 关键字段 | 注意 |
|---|---|---|
| `laser_scan` | `angle_min/max`、`angle_increment`、`ranges[]` | 角度分辨率决定定位精度 |
| `image` | `width/height`、`encoding`、`step`、`data` | `encoding` 与真实字节不符会颜色错乱且不报错 |
| `point_cloud2` | `point_step`、`fields[]`、`data` | 有序/无序影响遍历方式 |
| `camera_info` | `k[]`、`d[]`、`width/height` | 深度反投影必需 |
| `imu` | 角速度、线加速度、协方差 | 协方差全零会让滤波器失去权重依据 |

第三条要按 `fields[]` 里每项的 `offset` / `datatype` 解析，不能假定 `x,y,z` 紧挨着。

## 占据栅格：在 `map_msgs` 里

一个常见误会是去 `nav_msgs` 找 `OccupancyGrid`。它在 `map_msgs/occupancy_grid.proto`：

| 字段 | 类型 | 含义 |
|---|---|---|
| `header` | `Header` | 时间与坐标系 |
| `info` | `MapMetaData` | 分辨率、宽高、原点、加载时间 |
| `data` | `repeated sint32`（packed） | 每格一个值：`-1` 未知，`0–100` 占用度 |

`nav_msgs` 里放的是 `costmap`、`path`、`odometry`、`route`、`speed_limit` 与 `voxel_grid`。两者都用
栅格，但语义不同：占据栅格是「测出来的世界」，代价地图是「规划算出来的通行成本」。

## 几何怎么换算

`MapMetaData` 五个字段决定一切：

| 字段 | 作用 |
|---|---|
| `resolution` | 每格多少米 |
| `width` / `height` | 列数 / 行数 |
| `origin` | 左下角（第 0 行第 0 列）在 `map` 系下的位姿 |
| `map_load_time` | 地图写入时间 |

世界坐标与格索引的换算：

$$
x_g=\left\lfloor\frac{x-x_0}{r}\right\rfloor,\qquad
y_g=\left\lfloor\frac{y-y_0}{r}\right\rfloor,\qquad
\text{idx}=y_g\cdot W+x_g
$$

索引是**行优先**：先沿 $x$ 走完一行，再换下一行。`origin` 是格子的左下角而不是中心，这一点在
对齐激光与地图时会造成半个格的分辨率偏差——0.05 m 分辨率下就是 2.5 cm。

## `-1` 在线上占几个字节

proto3 没有 `int8`，所以 `data` 用 `repeated sint32` 并 packing：

| 值 | 含义 | 编成 | 字节数 |
|---|---|---|---|
| `-1` | 未知 | `0x01` | 1 |
| `0` | 自由 | `0x00` | 1 |
| `100` | 满占用 | `0xC8 0x01` | 2 |

`sint32` 先做 zigzag：$-1\mapsto 1$，所以未知格仍然只占一个字节，与 ROS 的 `int8[]` 同宽。这正是
注释里写「Unknown -1 is one byte on the wire」的原因。换成 `int32` 后果更糟：负数按 64 位补码编码，
一个 `-1` 要占 10 个字节，整张图体积翻好几倍。

## 增量更新

`OccupancyGridUpdate` 只带一块矩形：

| 字段 | 含义 |
|---|---|
| `x` / `y` | 左上角格索引 |
| `width` / `height` | 这块的尺寸 |
| `data` | 同编码的 `repeated sint32` |

消费方必须把这块贴回原图，`x/y` 是**格索引**不是米。贴错位置的表现是「地图局部抖动」——
原地图不动，只有一小块来回跳。

## 坐标与时间

| 要求 | 原因 |
|---|---|
| `header.frame_id` 一致 | 否则无法与其它观测对齐 |
| `stamp` 用采集时刻 | 用处理时刻会让运动中的观测错位 |
| `origin` 的朝向通常为单位四元数 | 旋转过的原点极易被忽略 |

## 失效条件

| 条件 | 现象 |
|---|---|
| 去 `nav_msgs` 找 `OccupancyGrid` | 编译报找不到类型 |
| `resolution` 单位写成厘米 | 地图放大 100 倍 |
| `origin` 当格中心用 | 整体偏移半格 |
| `data` 顺序当列优先 | 图像旋转 90° |
| 增量更新的 `x/y` 写成米 | 贴到错误的角落 |

## 小结

传感器与地图消息分四组：`sensor_msgs`（28）、`map_msgs`（11）、`nav_msgs`（10）、`vision_msgs`（22）。
`OccupancyGrid` 在 `map_msgs`，几何由 `resolution`/`origin`/宽高决定，索引行优先，`-1` 在线上仍是
一个字节。

## 延伸阅读

- 核心几何类型：[核心消息类型](06_core_msgs.md)
- 视觉结果字段：[视觉检测](../10_Perception/07_vision_detection.md)
- 坐标变换：[坐标变换](../05_Framework/09_transform.md)
- 全量字段表：[传感器](fields/sensor.md)、[地图](fields/map.md)

接下来读：[导航与规划消息](08_nav_planning_msgs.md)。
