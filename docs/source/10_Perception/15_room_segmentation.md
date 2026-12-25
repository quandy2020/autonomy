# 房间分割

房间分割把一张占据栅格变成「结构墙 + 房间编号」两层数据。它不训练模型，全部是几何处理：先估主墙
方向、滤掉杂波，再用距离变换加分水岭把自由空间切开，最后按开口宽度决定哪些区块其实是同一间房。

实现在 `autonomy/perception/room_segmentation/`，纯 C++17，不依赖 ROS、Python、OpenCV 或 SciPy；
对外是一个 autolink 服务，请求与响应都用现有 `automsgs` 消息，没有新增类型。

![主墙方向、结构墙提取、分水岭合并与两层输出](images/fig_room_segmentation.png)

四格对应四步：左一用 Hough 投票找主方向，左二沿主方向做匹配线滤波去掉散点，右一是距离变换加
种子与合并，右四是写回的两层。下面两块是契约与缺省参数——所有可调项都以命令行 flag 形式暴露。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| 室内平面地图划分房间 | 适用 | 假设墙是直线段，曼哈顿布局最稳 |
| 房间之间有大开口（开放式厨房） | 需调阈值 | 开口宽于 `merge_width_m` 会被并成一间 |
| 非结构化环境（园区、野外） | 不适用 | 没有「墙」可提取 |
| 需要语义类别（厨房/卧室） | 不适用 | 只给几何编号，不给类别 |
| 需要在线连续更新 | 需自行驱动 | 服务按请求处理单帧，不订阅话题 |

它的输出是**结构**，不是**语义**：`room_id` 只是编号，配合外部标注才能知道哪间是厨房。

## 服务契约与输入输出

| 项 | 内容 |
|---|---|
| 进程 | `autonomy.perception_room_segmentation`，缺省服务名 `/perception/room_segmentation/process_map` |
| 请求 | `automsgs.msgs.map_msgs.OccupancyGrid` |
| 响应 | `automsgs.msgs.map_msgs.GridMap`，两层 float 数据 |
| 算法库 | `perception_room_segmentation` |
| 验证客户端 | `perception_room_segmentation_client`（PGM 进、PGM/PPM 出） |
| 测试 | `autonomy.perception.room_segmentation_test`（需开 `BUILD_TESTING`） |

两层数据的含义：

| 层 | 取值 | 含义 |
|---|---|---|
| `clean_occupancy` | `-1` / `0` / `100` | 未知 / 空闲 / 结构墙 |
| `room_id` | `0..N` | `0` 表示非房间，`1..N` 是房间编号 |

`info.resolution`、`info.length_x/y`、`info.pose` 与请求地图保持一致，所以房间面积可以直接用
`room_id` 的像素数乘 $\Delta^2$ 重建，不需要额外字段。

## 算法

### 占用分级

输入按三个区间分级，边界值取 `occupied_value` 与 `free_value`：

| 区间 | 判定 |
|---|---|
| $-1$ | 未知 |
| $0 \le v \le 19$ | 空闲 |
| $v \ge 65$ | 占用 |
| $20 \le v \le 64$ | 按未知处理（既不算空也不算墙） |

第三行容易被忽略：中间灰度不参与分割，未知格会同时充当「不能通过」与「不是墙」，既不进距离变换的
种子，也不进结构墙。

### 主墙方向：投影 Hough

对每个占用像素 $(x, y)$，按角度 $\theta_k = 0.5^\circ \cdot k$ 投票到极坐标参数 $\rho$：

$$
\rho = x\cos\theta_k + y\sin\theta_k
$$

投票累积后对角度轴做**环形**平滑（$0^\circ$ 与 $180^\circ$ 是同一个方向，首尾必须相接），再取峰值。
保留的峰数由 `max_directions` 决定：取 2 就是一组正交曼哈顿对，取 4 会再保留一组垂直对。

平方米级的户型通常只需要一组正交方向。取 4 的代价是匹配滤波要跑四遍，且斜向杂波更容易被当成墙。

### 结构墙：匹配线滤波

沿每个主方向 $\theta$ 做长度 $L$ 的线积分：

$$
S_\theta(p) = \sum_{j=-L/2}^{L/2} \mathbf{1}\big[\text{occupied}(p + j\,\mathbf{u}_\theta)\big]
$$

只有连续段长达到 `wall_length_m`（缺省 0.25 m）的响应才算墙；随后把面积小于 `min_wall_area_m2`
（缺省 0.02 m²）的连通块整块删掉。这一步同时完成了「补断墙」与「去散点」：家具边缘是断的，通不过
长度门限；孤立噪点连不成段，直接被面积门限清掉。

### 距离变换与种子

结构墙与未知格共同构成屏障集合 $B$，对每个自由格求到 $B$ 的切比雪夫距离：

$$
D(p) = \min_{q \in B} \max\big(|p_x - q_x|,\ |p_y - q_y|\big)
$$

实现用 8 邻域 BFS 一次算出全图，复杂度与格数线性相关。图上 $D$ 就是「离最近的墙/未知有多远」，
房间中心自然成为局部极大值。

种子不是所有局部极大值，而是满足两条：$D \ge$ `min_seed_distance_m`（缺省 0.35 m），且彼此间距不小于
`seed_spacing_m`（缺省 2.5 m）——按 $D$ 从大到小贪心取，先取的吃掉周围一圈。这条非极大抑制保证一个
大房间不会被塞进十几个种子。

### 分水岭与开口合并

种子按 $D$ 从高到低做优先洪泛（4 邻域扩展，层级就是 $D$）。两个标签相遇时记录该处的半宽
$w = \min(D(a), D(b))$，同一对标签只保留最大的 $w$。然后按开口宽度决定要不要并回一间：

$$
2w \ge \text{merge\_width\_m} \;\Longrightarrow\; \text{合并}
$$

这条判据是整个算法里最该按现场调的一项。门（约 0.8 m）与开放式通道（2 m 以上）之间只有几倍差距，
门限设在 0.75 m 时前者分开、后者合并；户型里全是宽门洞时这个值必须上调，否则每间房都被并成一间。

### 轮廓与几何量

合并后按面积过滤（小于 `min_room_area_m2` 的块丢弃），对每个房间做 Moore 邻域轮廓跟踪，再用
Ramer–Douglas–Peucker 简化（$\epsilon$ 固定 1.5 像素，不暴露为参数）。几何量由轮廓点的协方差给出：

$$
\psi = \tfrac{1}{2}\operatorname{atan2}\big(2\sigma_{xy},\ \sigma_{xx} - \sigma_{yy}\big)
$$

把轮廓投影到 $\psi$ 与其法向，得到有向包围盒的宽高；若高大于宽就交换并把 $\psi$ 加 $90^\circ$，最后把
$\psi$ 规整到 $(-90^\circ, 90^\circ]$。所以输出的 `yaw_rad` 是「房间长边方向」，不是「门朝向」。

## 数据流

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  OG["OccupancyGrid"] --> CL["分级 -1 / ≤19 / ≥65"]
  CL --> HG["投影 Hough：0.5° 分箱，环形平滑取峰"]
  HG --> FL["匹配线滤波 + 去小连通域 → clean_occupancy"]
  FL --> BFS["8 邻域 BFS 距离 → 种子，间距抑制"]
  BFS --> FF["4 邻域洪泛 + 记录接缝半宽"]
  FF --> MG["按 2w 合并"]
  MG --> OB["面积过滤 → 轮廓 → RDP → OBB"]
  OB --> RT["room_id 与房间表"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class OG,CL,HG,FL,BFS,MG,OB,RT process
  class FF data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

整个过程是单帧、无状态：同一个请求两次得到同样的结果，没有跨帧记忆，也没有时间戳依赖。

## 参数

全部参数都是命令行 flag，缺省值来自 `Options` 结构体。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--service` | string，`/perception/room_segmentation/process_map` | 服务名 | 客户端指向别的名字会一直等不到响应 |
| `--wall-length-m` | double，0.25 | 匹配线滤波的最短墙段 | 调大则短墙（卫生间隔断）被删 |
| `--min-wall-area-m2` | double，0.02 | 墙块最小面积 | 调大会把真实短墙当噪点清掉 |
| `--min-room-area-m2` | double，2.0 | 房间最小面积 | 调大会吞掉储藏间、卫生间 |
| `--merge-width-m` | double，0.75 | 宽于此的开口合并 | 调小则连门都被并成一间，调大则开放式空间被切碎 |
| `--seed-spacing-m` | double，2.5 | 种子最小间距 | 调小则大房间被切成多块 |
| `--min-seed-distance-m` | double，0.35 | 种子离墙的最小距离 | 调大则窄房间长不出种子，整间丢失 |
| `--max-directions` | int，2 | 保留的主方向数：2 曼哈顿对、4 再加一组 | 调 4 会引入斜向伪墙 |

RDP 的 $\epsilon=1.5$ 像素、8 邻域距离、4 邻域扩展、轮廓跟踪方式都是写死的，改不了；要改只能动代码。
占用/空闲阈值（65 与 19）也只在 `Options` 里有字段、没有对应 flag——地图发布方改了三档语义时，
只能改代码重编，命令行调不到。

## 使用指南

先编译出服务与客户端，再起服务：

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy

source install/setup.bash
autonomy.perception_room_segmentation \
  --service /perception/room_segmentation/process_map
```

另开一个终端，用自带的 YAML 地图跑一次：

```bash
perception_room_segmentation_client \
  --map autonomy/perception/room_segmentation/maps/simona-house.yaml \
  --service /perception/room_segmentation/process_map \
  --out-dir /tmp/room_segmentation
```

三个产物正好对应三段中间结果：

| 文件 | 看什么 |
|---|---|
| `clean_map.pgm` | 墙体是否连续、散点是否清干净 |
| `rooms.pgm` | 房间是否被正确切开、有没有多切或漏切 |
| `overlay.ppm` | 原图 + 去噪 + 房间着色的叠加，用于对照现场 |

调参时按这个顺序改，一次只动一项：

1. 先看 `clean_map.pgm`。墙断断续续就降 `--wall-length-m`，杂点多就升 `--min-wall-area-m2`。
2. 再看 `rooms.pgm` 是否被过度合并。整层被并成一间就升 `--merge-width-m`。
3. 房间被切碎就升 `--seed-spacing-m`；小房间整间消失就降 `--min-room-area-m2` 或 `--min-seed-distance-m`。
4. 最后才动 `--max-directions`：户型有明显斜墙时才考虑取 4。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 服务调用一直无响应 | 服务名不一致，或服务没起 | 核 `--service` 与进程状态 |
| `room_id` 全是 0 | 没有种子：`min_seed_distance_m` 过大或地图全是窄通道 | 降低该阈值 |
| 整层只有一个房间 | 开口都宽于 `merge_width_m` | 上调合并宽度 |
| 一间房被切成两三块 | 种子太密或开口被判成窄缝 | 升 `seed_spacing_m` 或降 `merge_width_m` |
| 墙被吃掉一半 | `wall_length_m` 或 `min_wall_area_m2` 太大 | 降到 0.15 与 0.01 量级试 |
| 斜向伪墙 | `max_directions` 设成 4 | 改回 2 |
| 房间边界锯齿明显 | 分辨率太低，RDP 只能简化不能补 | 提高地图分辨率 |
| `yaw_rad` 与门朝向不符 | 它是长边方向，不是门方向 | 按需另行计算 |

## 小结

房间分割是一条五步几何流水线：按三档阈值分级、用投影 Hough 找主方向、沿主方向做匹配线滤波得到结构
墙、在切比雪夫距离场上用抑制过密的种子做分水岭、再按「开口两倍半宽是否超过 `merge_width_m`」把该合并
的区块并回一间。它无状态、单帧、不新增消息，输出两层数据：`clean_occupancy` 给结构，`room_id` 给编号。

## 延伸阅读

- 感知整体分工：[感知概览](01_overview.md)
- 栅格与代价的其它用法：[代价地图](../07_Map/03_costmap2d.md)
- 多层栅格与语义层：[多层栅格地图](../07_Map/04_grid_map.md)

接下来读：[激光 3D 检测（CenterPoint）](16_lidar_centerpoint.md)。
