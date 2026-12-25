# 多层栅格地图

2D 栅格能回答「这里有没有障碍」，回答不了「这里的地面多高、多陡」。多层栅格在同一张 XY 网格上叠放
多层浮点数据，为起伏地形与控制器评分提供输入。

## 问题与适用场景

| 场景 | 2D 栅格够不够 | 原因 |
|---|---|---|
| 室内平地导航 | 够 | 地面高度恒定，障碍即墙 |
| 园区坡道 | 不够 | 同一 XY 位置的地面高度不同 |
| 越野与台阶 | 不够 | 需要坡度与粗糙度判断能否通过 |
| 机械臂底盘协同 | 不够 | 姿态参考需要局部地面平面 |

## 数据结构

![层名到矩阵的映射与四条读法](images/fig_grid_map_layers.png)

左边四张网格式意图叠在同一张 XY 网格上，层名就是查找键；右边四条是读这张图的关键：高程是基础层、
`basicLayers` 决定一格算不算有效、派生层在更新时算、内存随层数线性增长。底部那两行是要区分的两种
失效——NaN 是没数据，Inf 或离谱高程是数据不可信。

结构上与 2D 栅格唯一的区别是「每格不只有一个值，而有一组值」。`GridMapWrapper` 构造时按 `layers`
建层，`options.layers` 为空则只建 `elevation` 一层。

| 层 | 物理含义 | 本仓库状态 |
|---|---|---|
| `elevation` | 地面高度 | `GridMapWrapper` 默认建这一层 |
| 法向 | 局部平面朝向 | 由 `grid_map_filters/normal_vectors_filter` 生成 |
| 曲率 | 局部弯曲程度 | 由 `grid_map_filters/curvature_filter` 生成 |
| 坡度、粗糙度 | 通行性与舒适度 | 没有现成层，需按下面的公式从高程派生 |

最后一行是本页最容易被误读的地方：坡度不是一个开箱即用的图层，而是一段要自己接的计算，
上游只提供了法向、曲率与邻域统计这些原料。

## 数学原理

本节从高程面出发，依次得到坡度与粗糙度。**平面拟合。** 在 $(2k+1)\times(2k+1)$ 的格窗内，把高程拟合成平面

$$
z(x, y) = a x + b y + c
$$

写成最小二乘 $A\theta = z$，$\theta = [a, b, c]^{\top}$，正规方程为

$$
A^{\top} A\, \theta = A^{\top} z
$$

窗口内至少要有三个不共线的有效格，否则 $A^{\top}A$ 奇异，解不出平面。

**坡度。** 平面法向为 $n \propto (-a, -b, 1)$，归一化后

$$
\theta_{\text{slope}} = \arccos(n_z) = \arctan\sqrt{a^{2} + b^{2}}
$$

两种写法等价：用邻域法向（`normal_vectors_filter` 的输出）算 $\arccos(n_z)$，或者直接用拟合系数算
$\arctan$，得到同一个角度。

**粗糙度。** 取窗口内残差的均方根：

$$
R = \sqrt{\frac{1}{N}\sum_{i=1}^{N}\big(z_i - \hat{z}_i\big)^{2}}
$$

$\hat{z}_i$ 是拟合平面在该格的高度。平面地形 $R \approx 0$，碎石地面 $R$ 明显大于 0；它衡量的是
「偏离平面的程度」，不是绝对起伏。

**数值示例。** 每米升高 0.1 米对应 $\arctan 0.1 \approx 5.7^\circ$。轮距 0.5 米的底盘，拟合窗口
至少要覆盖 0.5 米，否则左右轮落在不同平面上，姿态参考会来回跳。

窗口大小的取舍：窗口越小，越容易把单点噪声当成坡；窗口越大，坡道起点会被抹平。工程上取
「略大于轮距」的一档，并按底盘重新标定。

## 数据流与接口

这层只负责「一张可以查询的 2.5D 图」，点云投影与发布通道由调用方接管：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["点云 + 位姿"] --> B["调用方栅格化"]
  B --> C["elevation 层"]
  C --> D["中值 / 均值滤波"]
  D --> E["法向、曲率、坡度、粗糙度"]
  E --> F["GridMapWrapper::getGridMap()"]
  F --> G["publishMap() 准备 protobuf 快照"]
  G --> H["调用方的 Writer 发出"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,H entry
  class C,D,E process
  class A,F,G data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 输入 | 输出 | 说明 |
|---|---|---|---|
| `setGeometry` | 分辨率、长宽、中心 | 零尺寸问题在此决定 | 三项必须都大于 0 |
| `getGridMap()` | 无 | 底层 `grid_map::GridMap&` | 写层由调用方完成 |
| `loadMap(file)` | 文件路径 | 成功与否 | 失败只记日志，原图不变 |
| `publishMap()` | 无 | `lastPublishedMessage()` | 必须先 `Start()` |

`publishMap()` 不直接写通道：它把当前图层转成 `grid_map_msgs/GridMap` 快照，等持有 writer 的调用方发送。
这条边界让同一张图可以被不同进程以不同频率发布，代价是「忘了发」不会报错，只会看到图不更新。

## 构建

| 步骤 | 输入 | 输出 | 由谁做 |
|---|---|---|---|
| 点云对齐 | 传感器点云与位姿 | 世界坐标点 | 调用方 |
| 栅格化 | 世界坐标点 | 每格高度统计 | 调用方写入 `elevation` |
| 平滑 | 原始高度 | 连续高度面 | `median_fill_filter` 或 `mean_in_radius_filter` |
| 派生 | 高度面 | 法向、曲率、坡度、粗糙度 | `normal_vectors_filter`、`curvature_filter` 或自算 |

第三步不能省：多帧叠加后高度会出现尖刺，直接用于控制会让车辆抖动。

`GridMapWrapper` 自己不做点云投影，它提供 `getGridMap()` 暴露底层 `grid_map::GridMap`，写层由使用方
完成；`loadMap(file)` 从文件装载，装载失败只记日志、原图不变；`publishMap()` 把当前图层转成 `map_msgs/GridMap`
发出去，但必须先 `Start()`，否则只打一条「Cannot publish stopped GridMap」的警告。

## 参数

参数在 `autonomy/map/proto/map_grid_option.proto` 的 `GridMapOptions` 里，构造时一次读完。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `layers` | repeated string，空 | 要建的图层名；空则只建 `elevation` | 层名拼错，后面的 filter 读不到输入层 |
| `basic_layers` | repeated string，空 | 哪些层决定一格是否有效 | 设错会把有效区判成未知，或反过来 |
| `resolution` | double，0 | 每格边长，米 | 三项任一为 0 就不设几何，栅格停在零尺寸 |
| `length_x`、`length_y` | double，0 | 地图边长，米 | 同上；也只影响几何，不影响分辨率 |
| `position_x`、`position_y` | double，0 | 地图中心在世界系的位置 | 中心偏了，远处点落在图外 |
| `frame_id` | string，空 | 几何与消息的坐标系 | 与 TF 不一致时点云投不进图 |
| `name` | string，空则 `grid_map` | 实例名 | 多图并存时按名查找会混 |
| `enabled` | bool，false | 是否启用这张图 | 关掉后上层拿不到地图 |
| `map_file` | string，空 | 从文件装载初值 | 路径错则装载失败，图仍是空 |

`resolution`、`length_x`、`length_y` 三项缺省都是 0，而构造函数只在三者都大于 0 时才调用 `setGeometry`。
也就是说**不显式配置就得到一个零尺寸的图**，读出来全是空——这类问题不会报错，只会表现为「地图没数据」。

## 使用指南

启用一张图至少写四项，缺一项就得到零尺寸图：

```text
GridMapOptions {
  enabled: true
  frame_id: "map"
  resolution: 0.05
  length_x: 20  length_y: 20
  layers: "elevation"
}
```

启动后按三步验证：

1. 调 `Start()`，确认日志里没有 `Cannot publish stopped GridMap`。
2. 写入一帧点云后查 `getGridMap().getSize()`，两个维度都应大于 0。
3. 调 `publishMap()`，确认 `lastPublishedMessage()` 非空，且其 `layers_size()` 等于配置的层数。

第三步返回 0 层，说明 `layers` 为空或层名拼错；图有尺寸但全是未知格，先查 `frame_id` 与点云位姿是否
在同一坐标系。


| 用法 | 做法 | 注意 |
|---|---|---|
| 通行性判定 | 坡度超过阈值即不可通行 | 阈值需按车型标定 |
| 速度限制 | 粗糙度大则降速 | 与控制器参数联动 |
| 姿态参考 | 用高程拟合局部平面 | 平面拟合窗口要大于轮距 |

第三条容易被写成「直接用单格高度」，结果是车辆跟随地面细碎起伏抖动。

## 成本

| 项 | 量级 | 说明 |
|---|---|---|
| 内存 | 单层格数乘四字节乘层数 | 200 米见方四层约 256 MB |
| CPU | 每次更新遍历受影响格 | 与传感器视场相关 |
| 延迟 | 平滑与派生占主要部分 | 分辨率越高越明显 |

三项都随分辨率平方增长，这是它只用于必要场景的原因。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 地图始终为空 | `resolution` 或边长没配，几何为零 | 三项都显式给值 |
| 坡道被判为墙 | 坡度阈值过低 | 按车型重标 |
| 地面高度跳变 | 未平滑 | 增加平滑步骤 |
| 控制抖动 | 直接用单格高度 | 改为平面拟合 |
| 内存暴涨 | 层数或分辨率过高 | 降层数，增大分辨率 |
| 派生层全 NaN | 层名拼错或未建 | 先核 `layers` 与实际读取的名字 |

## 小结

多层栅格在同一张网格上叠放高程与派生量，代价是内存与计算。本仓库内置的只有 `elevation`，法向与曲率
由 filter 生成，坡度与粗糙度要按拟合平面自己算。构造时三项几何参数缺一不可，缺了就是一张空图。

## 延伸阅读

- 代价地图：[代价地图](03_costmap2d.md)
- 组件选择：[组件总览](02_map_components.md)
- 控制如何消费地形：[控制章节](../09_Control/00_guide.md)

接下来读：[ESDF 距离场](05_esdf.md)。
