# 代价地图

代价地图是规划与控制的直接输入：它把「哪里不能走」和「走这里有多贵」表达成一张二维代价
网格。语义与主流实现对齐，配置项名称保持一致，便于迁移。实现位于
`autonomy/map/costmap_2d/`。

## 问题与适用场景

栅格地图只表达「占据」与「空闲」两种状态。机器人有体积、有定位误差、有传感器噪声，只在
占据格上判定碰撞会频繁擦碰。代价地图在占据格周围铺一层按距离衰减的代价值，规划器因此可以
在「贴墙但能过」与「绕远但安全」之间做取舍。

| 场景 | 结论 | 理由 |
|---|---|---|
| 全局规划（20 m 见方） | 适合 | 静态层加膨胀层，一次生成长期复用 |
| 局部避障（5 m 滚动窗口） | 适合 | 障碍层 10 Hz 刷新，覆盖动态障碍 |
| 三维障碍（桌底、悬空物） | 需要体素层 | 二维投影无法表达垂直方向 |
| 超大地图离线规划 | 谨慎 | 内存与更新时间与格数成正比 |
| 需要语义信息 | 配合语义地图 | 代价地图只表达可通行性 |

## 数学原理

代价值取 $0$ 到 $255$ 的整数，其中 254 表示致命障碍，253 表示内切膨胀，0 表示自由。膨胀层的
赋值规则在 `map/costmap_2d/layers/inflation_layer.hpp` 的 `computeCost`：

$$
c(n)=
\begin{cases}
254 & d=0\\
253 & 0<d\cdot r\le r_{\text{inscribed}}\\
252\cdot\exp\bigl(-f\,(d\cdot r-r_{\text{inscribed}})\bigr) & d\cdot r>r_{\text{inscribed}}
\end{cases}
$$

$d$ 是以格为单位的到最近障碍的距离，$r$ 是分辨率（米每格），$f$ 是 `cost_scaling_factor`，
$r_{\text{inscribed}}$ 是由足迹算出的内切半径。

两个参数在两处取值不同：`planning/conf/planner.pb.txt` 与 `system/conf/autonomy.pb.txt` 写的是
0.25 / 12，`system/conf/exploration.pb.txt` 用 0.2 / 3，而 `inflation_layer.cpp` 在没有
`inflation_layer` 配置块时回落到 0.55 / 10。改之前先确认改的是哪一份配置。

:::{note}
**`inflation_radius` 小于内切半径时不会自动钳位。** 只打一条 `AERROR`：膨胀照旧按配置半径执行，
内切圈仍是 253。日志里出现这行说明配置本身不合法，不是程序已经纠正过。
:::

![膨胀层的代价衰减](images/fig_costmap_inflation.png)

黑色两格是障碍，粉色深浅是衰减后的代价。取 $f=12$、$r=0.05$、内切半径 0.16 m：离障碍
0.5 m 处的代价是 $252e^{-12\times 0.34}\approx 4.3$，已经接近自由；0.2 m 处是
$252e^{-12\times 0.04}\approx 156$。系数是 252 而不是 253，因为源码写的是
`(INSCRIBED_INFLATED_OBSTACLE - 1) * factor`。

这也解释了为什么把 `inflation_radius` 调大并不会让路径明显远离障碍：梯度的起点是内切半径，
膨胀半径只决定衰减到零的距离。

距离场本身用两遍扫描加队列传播计算，不逐格调用开方。实现细节在 `distance_matrix_` 与
`inflation_cells_`：先按行、按列算出整数距离表，再按距离分桶入队，一次遍历完成赋值。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  M["/map 占据栅格"] --> S["static_layer"]
  L["LaserScan"] --> O["obstacle_layer"]
  P["点云"] --> O
  P --> V["voxel_layer"]
  R["测距传感器"] --> RS["range_sensor_layer"]
  S --> U["更新边界内的栅格"]
  O --> U
  V --> U
  RS --> U
  U --> I["inflation_layer 膨胀"]
  I --> F["denoise_layer / filter"]
  F --> G["/global_costmap"]
  F --> LC["/local_costmap"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class R entry
  class S,O,P,V,RS,U,I,F process
  class M,L,G,LC data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

层按 `plugins` 列表的顺序叠加，膨胀层必须最后。顺序错的表现是障碍未被膨胀，或膨胀被后续层
覆盖。

并入主图的方式每层不同，所以次序才重要。下面是各层实际调用的合并函数：

| 层或过滤器 | 并入方式 | 细节 |
|---|---|---|
| `static_layer` | 覆盖或取最大 | `use_maximum` 缺省 false，走 `updateWithTrueOverwrite`，连未知一起覆盖 |
| `obstacle_layer` | 取最大 | `combination_method_` 硬编码为 1；0 覆盖、2 不覆盖未知两个分支没有配置入口 |
| `voxel_layer` | 同障碍层 | 继承 `ObstacleLayer`，共用这套合并 |
| `range_sensor_layer` | 取较大值 | 主图为未知或旧值更小时才写入 |
| `inflation_layer` | 取最大 | 每格 `max(旧值, 膨胀值)`；`inflate_unknown` 打开时未知格也写 |
| `denoise_layer` | 直接改主图 | 不走合并函数，按邻域大小就地翻转孤立组 |
| 三个过滤器 | 覆盖代价 | 禁区置致命、限速区压上限、二值化按阈值 |

插件面分两类：**6 个层**（`costmap_2d/layers/` 下 6 个实现，对应 `map_2d_option.proto` 的 6 个 `*Layer` 消息）与 **3 个过滤器**（`costmap_2d/filters/` 下除基类 `costmap_filter.cpp` 外的 3 个）。层与过滤器按 `plugins` 列表顺序叠加。

| 组件 | 类型 | 作用 |
|---|---|---|
| `static_layer` | 层 | 订阅 `/map`，把静态障碍写入主栅格 |
| `obstacle_layer` | 层 | 按传感器观测标记与清除障碍，支持射线追踪清除 |
| `voxel_layer` | 层 | 三维体素投影到二维，用于点云 |
| `range_sensor_layer` | 层 | 超声、红外等概率型测距 |
| `inflation_layer` | 层 | 按距离衰减赋予中间代价 |
| `denoise_layer` | 层 | 去除孤立噪点，`denoise_radius` 控制邻域 |
| `keepout_filter` | 过滤器 | 禁止通行区，覆盖代价为致命 |
| `speed_filter` | 过滤器 | 限速区，只降低代价上限不改可通行性 |
| `binary_filter` | 过滤器 | 阈值二值化，把中间代价压成通与不通 |

| 通道 | 类型 | 说明 |
|---|---|---|
| `/map` | `OccupancyGrid` | 静态地图，全局代价地图的输入 |
| `/global_costmap` | `OccupancyGrid` | 全局代价地图输出，20 m × 20 m |
| `/local_costmap` | `OccupancyGrid` | 局部代价地图输出，5 m × 5 m 滚动 |
| `/scan` | `LaserScan` | 障碍层默认观测源，`raytrace_max_range` 8 m（全局）、5 m（局部） |

## 参数

全局与局部各有一份配置，字段名相同、取值不同。下表默认值取自 `planning/conf/planner.pb.txt`
的 `costmap` 段（全局）与 `control/conf/controller.pb.txt` 的 `costmap_2d_options`（局部）。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `resolution` | double，0.05 | 米每格 | 改到 0.1 时 0.6 m 宽的门只剩 6 格，膨胀后封死 |
| `width` / `height` | int，20 / 20（全局）、5 / 5（局部） | 地图尺寸，单位米 | 全局图小于运行范围时远端目标直接失败 |
| `robot_radius` | double，0.2（全局）、0.16（局部） | 圆形足迹半径 | 小于实际尺寸时内切判定偏松，会擦碰 |
| `footprint.points` | 四个角点 | 矩形足迹，优先级高于 `robot_radius` | 填错会导致窄通道判为不可通行或反之 |
| `inflation_radius` | 仓库配置 0.25；代码缺省 0.55 | 膨胀影响范围 | 小于内切半径时路径贴墙；过大时窄门口封死 |
| `cost_scaling_factor` | 仓库配置 12；代码缺省 10 | 衰减指数 $f$ | 调大后代价集中贴障碍，路径贴墙；调小后整片区域代价趋同 |
| `update_frequency` | double，5（全局）、10（局部） | 重算频率，Hz | 局部降到 5 Hz 时快速障碍会被漏检 |
| `rolling_window` | bool，false（全局）、true（局部） | 是否随机器人平移 | 局部关闭后机器人走出地图就丢失代价 |
| `always_send_full_costmap` | bool，true | 是否每次发完整栅格 | 关闭后只发增量，可视化需要重建 |

`static_layer` 与 `inflation_layer` 的常用字段：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `static_layer.map_topic` | string，`/map` | 静态地图来源 | 话题不一致时全局图始终为空 |
| `static_layer.lethal_cost_threshold` | int，65 | 判为致命的占据阈值 | 建图常用 65 到 99 表示墙体，阈值高于上界时墙变自由 |
| `static_layer.trinary_costmap` | bool，true | 是否输出三值（自由、未知、占据） | 关闭后中间概率被压平，未知区失去区分 |
| `static_layer.track_unknown_space` | bool，true | 是否保留未知区 | 关闭后未知区被当成自由，规划会直接穿进去 |
| `inflation_layer.inflate_unknown` | bool，false | 是否膨胀未知区 | 打开后未知区周围也产生代价，探索时视野收缩 |
| `obstacle_layer.raytrace_max_range` | double，8（全局）、5（局部） | 射线追踪清除的最远距离 | 过大时远处误清除，过小时障碍残留 |

`voxel_layer` 用于点云，参数在 `map_2d_option.proto` 的 `VoxelLayer` 消息里：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `z_voxels` | int32，10（上限 16） | 每列体素数 | 超过 16 被 `min(size_z, 16)` 静默截断 |
| `z_resolution` | double，0.2 | 垂直分辨率，米 | 与水平分辨率差太多时，斜射点落错层 |
| `origin_z` | double，0.0 | 最底层体素的世界 z | 抬高后地面点全部落到图外 |
| `max_obstacle_height` | double，2.0 | 参与体素化的最高点 | 这一项与障碍层同名项不同：它**会**生效 |
| `mark_threshold` | int32，0 | 判定致命所需的已标记层数 | 0 与 1 都是一次命中即致命，要两格才得设 2 |
| `unknown_threshold` | int32，15 | 未观测层的位掩码偏移 | **当前不生效**：只被赋值，没有读取点 |
| `publish_voxel_map` | bool，false | 是否发布体素可视化 | 打开后带宽与序列化开销上升 |

![一列 32 位里 16 层的位布局：偶数位记已标记，奇数位在本实现中没有读取点](images/fig_voxel_word.png)

一个 $(x,y)$ 列就是一个 32 位字，16 层各占两位：低位放 $z=0$，偶数位记「已标记」，
奇数位记「未知」。`unknown_threshold` 想移动的是未知位的偏移，本实现没有读取点，
16 个奇数位写入后无人消费；真正参与判定的只有偶数位。

内存只与水平格数有关：每个 $(x, y)$ 列占一个 32 位字，每层用 2 位（已标记 / 未知），
所以 $16 \times 2 = 32$ 位刚好装满，这也是 `z_voxels` 上限为 16 的原因。全局图 400×400 格时体素存储约 640 KB，
与 `z_voxels` 取 10 还是 16 无关。

## 使用指南

先确认两个代价地图都在发布，再谈调参：

```bash
autolink channel info /global_costmap
autolink channel info /local_costmap
autolink channel hz /global_costmap   # 全局 5 Hz
autolink channel hz /local_costmap    # 局部 10 Hz
```

在 autoviz 里看代价地图要打开栅格显示，颜色映射与代价值一一对应，深蓝到红是 0 到 254。
排查「路径贴墙」时按这个顺序看：

```text
1. 障碍是否真的进了代价地图（看黑色格）
2. 膨胀是否存在（看障碍周围的粉色渐变）
3. 渐变范围对不对（inflation_radius / cost_scaling_factor）
4. 内切半径是否合理（footprint 与 robot_radius 谁在生效）
```

修改层顺序或增删插件后必须重启对应进程。`plugins` 列表在进程启动时读取，运行中改配置不会
生效。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 代价地图全空 | `static_layer.map_topic` 与实际上游不一致 | 用 `autolink channel info /map` 核对名称 |
| 墙看不见、能直接穿过 | `lethal_cost_threshold` 高于建图上界 | 降到 65 |
| 窄门口被封死 | `inflation_radius` 大于门宽的一半 | 降到 0.2，或缩小 `robot_radius` |
| 路径贴墙 | `cost_scaling_factor` 过大 | 降到 8 到 10 |
| 障碍残留不消失 | `raytrace_max_range` 过小 | 提高到 5 到 8 |
| 局部图不跟随机器人 | `rolling_window` 关闭 | 打开它 |
| 未知区被当成可通行 | `track_unknown_space` 关闭 | 打开它，或保持 `allow_unknown: false` |

## 小结

代价地图把占据信息变成可优化的代价场：内切半径决定「贴多近算危险」，衰减指数决定
「多远开始变便宜」，膨胀半径决定「影响到哪里为止」。层顺序、地图尺寸与刷新频率决定它能
不能及时反映世界。

## 延伸阅读

- 地图组件总览：[地图组件](02_map_components.md)
- 2.5D 栅格：[Grid Map](04_grid_map.md)
- 全局规划如何使用代价地图：[NavFn 规划器](../08_Planning/03_navfn.md)
- 局部控制如何使用：[控制架构](../09_Control/01_architecture.md)
