# 障碍感知

障碍感知把「传感器看到的」变成「规划认为不能走的」。它不是一个独立算法，而是代价地图障碍
层的配置与调校。本页按 `autonomy/map/costmap_2d/layers/obstacle_layer.cpp` 与
`map_2d_option.proto` 的实际字段展开。

![同一组射线同时完成标记与清除](images/fig_obstacle_rays.png)

看三件事：射线穿过的格子被置 `FREE_SPACE`，命中点被置 `LETHAL_OBSTACLE`，两者都止于
`raytrace_max_range`。右侧三条是这套实现里最容易踩的坑。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  IN["LaserScan / PointCloud2"] --> SRC["SensorSource：每个源一条 Reader"]
  SRC --> BUF["ObservationBuffer<br/>按时间戳取最近一帧 + 查 TF"]
  BUF --> UPD["updateBounds：先清除，再标记<br/>最后清 footprint"]
  UPD --> OUT["代价地图：FREE_SPACE / LETHAL_OBSTACLE"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class SRC,UPD process
  class IN,BUF,OUT data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

输入是各传感器源的原始扫描，输出是代价地图上的 `FREE_SPACE` 与 `LETHAL_OBSTACLE` 两类格子，
中间不产生独立消息。`Costmap2DWrapper::AttachSensorReaders()` 遍历 `obstacle_layer.sensor_sources`，逐个建 Reader；
`data_type` 只认 `LaserScan` 与 `PointCloud2`，其他值只打一条 `WARN` 并跳过。

## 参数

参数就是每个 `sensor_sources` 条目的字段，默认值来自 `obstacle_layer.cpp` 的 `onInitialize()`：

| 字段 | 默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `topic` | 空 → 用 map 的键 | 订阅通道 | 与发布端不一致时永远收不到 |
| `data_type` | 空 → `PointCloud2` | 数据种类 | 写错只告警，该源完全不生效 |
| `marking` | false | 是否标记 | 与 `clearing` 同时为 false 时按 `marking` 处理 |
| `clearing` | false | 是否清除 | false 时只标记不清除，移走的物体留下死格 |
| `raytrace_max_range` | 0 → 25.0 m | 标记与清除共用的最远距离 | 调小远处看不见；调大远处点稀疏易误标 |
| `raytrace_min_range` | 0 | 该距离内不清理 | 调大在车体周围留一圈「贴身墙」 |
| `min_obstacle_height` | 0 | 缓冲阶段的低点过滤，米 | 抬高有效；标记层默认 0，不再拦 |
| `max_obstacle_height` | 0 | 缓冲阶段的高点过滤，米 | 降低有效；抬过 2.0 无效 |

一个容易误读的点：源码把 `raytrace_max_range` **同时**赋给 `obstacle_max_range` 与
`raytrace_max_range`，所以「清除范围小于标记范围」这类错配在这个实现里不会出现。

## 高度过滤

标记阶段的判据很直接：

$$
\text{mark}(p) \iff h_{\min} \le p_z \le h_{\max} \;\wedge\; d_{\min} \le \|p - o\| < d_{\max}
$$

层默认 $h_{\min}=0$、$h_{\max}=2.0$ m，$d_{\max}=25$ m。低于 0 m（地面以下）与高于 2 m（天花板、
横梁、悬空管线）的点被直接丢弃。

:::{note}
**高度过滤分两次，所以这两个字段的效果不对称。** `SensorSource` 的值先写进 `ObservationBuffer`，
缓冲在把点云转成观测时按它过滤（`observation_buffer.cpp:221`）；
标记阶段又用层成员 `min_obstacle_height_`（0）与 `max_obstacle_height_`（2.0）过滤一次。

| 改法 | 结果 |
|---|---|
| 抬高 `min_obstacle_height` | 生效：缓冲先丢掉低点，层默认 0 不会再拦回来 |
| 降低 `max_obstacle_height` | 生效：缓冲先丢掉高点 |
| 抬高 `max_obstacle_height` 超过 2.0 | 无效：标记层仍在 2.0 处截断 |

要看更高的障碍（悬空管线、横梁），得改层默认值或代码，改配置没用。
体素层（`VoxelLayer`）另有一套同名变量，两层行为不一致。
:::

## 清除的范围

`raytraceFreespace()` 从传感器原点出发，沿每个点的方向把格子置 `FREE_SPACE`，范围是
$[d_{\min}, d_{\max})$。原点的 z 也参与距离计算，所以低位安装的雷达与高位安装的雷达清除
到的格子不同。

清除之后才是 `updateFootprint()`：把机器人轮廓覆盖的格子清成自由空间，避免「车自己留下的
障碍」。这一步由 `footprint_clearing_enabled` 控制，默认 true。

## 与视觉的分工

| 能力 | 激光或深度 | 视觉检测 |
|---|---|---|
| 几何精度 | 高 | 依赖标定 |
| 语义 | 无 | 有 |
| 远距离 | 受量程限制 | 受分辨率限制 |

几何用激光或深度，语义用视觉。把视觉框直接当障碍会把「远处的目标」变成「近处的墙」。

## 使用指南

| 检查 | 方法 | 判据 |
|---|---|---|
| 标记正确 | 放置实物 | 一秒内出现在代价地图 |
| 清除正确 | 移走实物 | 数秒内消失 |
| 膨胀合理 | 走最窄通道 | 可通过且不贴墙 |
| 高度合适 | 悬挂一根横梁 | 低于 `h_max` 的障碍应在图上出现 |

第二条常被忽略：只测「能不能看到障碍」，不测「障碍消失后能否恢复通行」，会在实际部署
中出现「路被永久封住」的问题。

障碍层按传感器源挂载（`autonomy/system/conf/autonomy.pb.txt`）：

```text
obstacle_layer {
  plugin: "libautonomy_map_layers_obstacle_layer.so"
  sensor_sources {
    key: "scan"
    value {
      topic: "/scan"
      data_type: "LaserScan"
      marking: true
      clearing: true
      raytrace_max_range: 8
    }
  }
  footprint_clearing_enabled: true
}
```

`data_type` 只认 `LaserScan` 与 `PointCloud2`；其他值只打 `WARN` 并跳过。

## 失效条件

| 条件 | 后果 |
|---|---|
| `clearing` 未设为 true | 物体移走后格子仍是 `LETHAL` |
| `raytrace_min_range` 大于车体半宽 | 贴边通过后留下一圈「贴身墙」 |
| `max_obstacle_height` 抬过 2.0 却只改了 proto 字段 | 不生效，标记层仍截在 2 m |
| `data_type` 拼错 | 该源静默失效，只有启动时一条 `WARN` |

四条都不会让程序崩溃，只会让地图「看起来怪」。

## 小结

障碍层是代价地图里唯一的动态层：标记与清除共用一条射线与一个量程，高度过滤上界固定在 2 m，下界可由配置抬高，
footprint 清除兜底。调参之前先确认 `marking` 与 `clearing` 是否都打开了。

## 延伸阅读

- 代价地图：[地图章节的代价地图](../07_Map/03_costmap2d.md)
- 传感器管线：[传感器管线](06_sensor_pipeline.md)
- 规划如何消费：[规划章节](../08_Planning/00_guide.md)

接下来读：[深度细化](09_depth_estimation.md)。
