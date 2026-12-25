# ESDF 距离场

ESDF（欧氏符号距离场）在每个体素里存「到最近障碍的距离」。规划与控制拿到的不是「这格能不能走」，
而是「这里离障碍还有多远、往哪个方向最安全」。实现位于 `autonomy/map/esdf/`，是对 FIESTA
（IROS 2019）的无 ROS 移植：概率占据 + 最近障碍双向链表 + 24 邻域 BFS。

## 问题与适用场景

代价地图用膨胀层近似距离：以障碍为中心按指数衰减，离障碍越远代价越低。它便宜，但只是近似，
同一圈等距线上的代价值并不相等，方向信息也没有。ESDF 直接给出精确距离与梯度，代价是需要
逐体素维护三维距离场。

| 场景 | 结论 | 理由 |
|---|---|---|
| 局部避障需要距离与方向 | 首选 | 梯度可直接作为斥力或约束方向 |
| 走廊、门洞的净空判断 | 适合 | 距离即净空，阈值直接可读 |
| 只需要「能过不能过」 | 用代价地图 | ESDF 的内存与更新成本更高 |
| 大范围室外点云 | 谨慎 | 内存与格数成正比，默认 10×10×2 m 只够局部 |
| 需要语义或地形高度 | 用其他表示 | ESDF 只表达几何距离 |

## 数学原理

占据概率用 log-odds 递推，命中加、丢失减，两端截断：

$$
L_k=\mathrm{clamp}\Bigl(L_{k-1}+\log\frac{p}{1-p},\ \log\frac{p_{\min}}{1-p_{\min}},\ \log\frac{p_{\max}}{1-p_{\max}}\Bigr)
$$

$p$ 取 `hit_probability`（0.70）或 `miss_probability`（0.35）。判定占据是把 $L$ 与阈值比较：

$$
\text{occupied}\iff L>\log\frac{p_{\text{occ}}}{1-p_{\text{occ}}}\quad (p_{\text{occ}}=0.80)
$$

默认参数下一次命中不足以判占据：单次 $\log(0.70/0.30)=0.847$ 小于阈值 $\log 4=1.386$，
两次命中才越过。这条性质在测试里以 `OneHitDoesNotOccupy` 与 `TwoHitsOccupy` 固定下来，
目的是让单帧噪声不能凭空造出障碍。

距离定义为到最近占据体素中心的欧氏距离，占据体素本身为 0，未更新过的体素为 `kInfinity`
（10000，表示「未知」而不是「很远」）：

$$
d(\mathbf{x})=\min_{\mathbf{o}\in\mathcal{O}}\lVert\mathbf{x}-\mathbf{o}\rVert_2
$$

连续距离场的梯度是单位向量，指向远离最近障碍的方向：

$$
\nabla d(\mathbf{x})=\frac{\mathbf{x}-\mathbf{o}^{*}}{\lVert\mathbf{x}-\mathbf{o}^{*}\rVert},\qquad \lVert\nabla d\rVert=1
$$

但 `GetDistanceWithGradient` 返回的不是这个解析量，而是三线性插值场的差分梯度：
相邻角点差值除以分辨率，三个分量各自乘 `inverse_resolution_`。两者在走廊里几乎一样，
在「两侧等距」的位置差别很大。

用合成场按同一套角点差分复算，分辨率 0.1 m：

| 位置 | 插值距离 | 梯度 | 范数 |
|---|---|---|---|
| 单点障碍旁 (0.15, 0.05) | 0.166 m（真值 0.158） | 指向障碍外侧 | 0.967 |
| 单点障碍远处 (0.65, 0.35) | 0.740 m（真值 0.738） | 同上 | 0.999 |
| 双点中线 y=0.00 | 0.500 m | $g_x=+1.000$，$g_y=-0.099$ | 1.005 |
| 双点中线 y=0.05 | 0.505 m | $g_x=+0.988$，$g_y=+0.099$ | 0.993 |

最后两行是关键：中线上两侧对称，理论梯度只应有 $y$ 分量；插值给出的却是 $g_x\approx+1$，
并把 $g_y$ 的符号在一格之内翻了过来。范数仍接近 1，方向却由插值决定，不由对称性决定。
沿梯度做的运动会在中线附近偏向其中一侧。

![走廊切片的距离场：颜色是距离，白线是等距线，箭头是梯度](images/fig_esdf_field.png)

图中是走廊切片，上下各一道墙，颜色是距离，白色等距线与墙面平行，箭头是梯度。中线距离最大
（2.0 m），越靠墙越暗。梯度在走廊中段左右反向，说明「最近障碍」在两侧切换——这正是符号
距离场能给出方向、而膨胀代价地图不能的原因。

增量更新是 FIESTA 的核心：每个占据体素与最近的空体素之间用双向链表相连，插入或删除障碍时
只重算链表上受影响的那一段，再从变化点向外按 24 邻域 BFS 传播。这样一次局部观测的代价与
「变化区域的表面积」相关，而不是与整张图相关。

查询用三线性插值，以避免体素离散化造成的阶梯：

$$
d(\mathbf{x})=\sum_{i=1}^{8}w_i\,d_i,\qquad \sum_i w_i=1
$$

$w_i$ 由查询点在所在体素内的相对坐标决定。`GetDistanceWithGradient` 同时返回插值距离与梯度。单测只断言方向、不断言范数（`GradientPointsAwayFromObstacle` 与 `GradientOnWallPointsAlongX`）；
仓库里唯一的上层调用方是 Sand 的局部 ESDF，它只用 `GetDistance`，带梯度的重载目前只有单测在用。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[深度 / 点云] --> B[IntegrateRay / IntegrateCloud]
  B --> C[占用缓冲 + 命中计数]
  C --> D[UpdateOccupancy：log-odds 融合]
  D --> E[insert / delete 队列]
  E --> F[UpdateESDF：24 邻域 BFS]
  F --> G[GetDistance / GetDistanceWithGradient]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,F,G process
  class E data
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方法 | 作用 |
|---|---|
| `SetOccupancy(position, occupied)` | 直接设置一个体素的观测（体素或世界坐标两个重载） |
| `SetProbabilities(...)` | 一次性改写五个概率参数 |
| `UpdateOccupancy(reset_to_full_map)` | 把累计观测融合为占据判定，产出增删队列 |
| `UpdateESDF()` | 按队列增量更新距离场 |
| `GetDistance(position)` | 查询距离，支持体素或连续坐标 |
| `GetDistanceWithGradient(position, &grad)` | 同时取距离与梯度 |
| `IntegrateRay(origin, point)` | 单条射线的自由/占据标记（Amanatides–Woo 体素遍历） |
| `IntegrateCloud(origin, points)` | 一帧点云的批量射线 |
| `SetUpdateRange(min, max, remember)` | 限制更新范围，只重算局部 |
| `OccupiedPoints()` | 列出当前占据体素，用于可视化与导出 |
| `CheckConsistency()` | 自检：距离与链表是否一致 |

`IntegrateRay` 会把射线沿途体素标为自由、终点标为占据，但有两条边界：短于 `min_ray_length`
的射线被丢弃（默认 0.5 m，避免机器人自身与地面噪点），长于 `max_ray_length` 的射线被截断到
球面上并只标自由（默认 5.0 m，避免远处稀疏点把墙「推远」）。

## 参数

参数定义在 `map/esdf/options.hpp`，全部有默认值。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `origin` | Vector3d，(-5, -5, -1) | 体素 (0,0,0) 的世界坐标 | 与定位原点不一致时整张图偏移 |
| `map_size` | Vector3d，(10, 10, 2) | 各轴范围，米 | 超出范围的点被丢弃，远处障碍不参与规划 |
| `resolution` | double，0.1 | 体素边长，米 | 细化一倍内存涨 8 倍；粗化则窄门洞消失 |
| `hit_probability` | double，0.70 | 命中观测的概率 | 调低则障碍出现慢，调高则单帧噪声成障碍 |
| `miss_probability` | double，0.35 | 丢失观测的概率 | 调高则障碍清除慢，动态物体会留下残影 |
| `min_probability` / `max_probability` | double，0.12 / 0.97 | log-odds 截断范围 | 范围过窄时状态饱和，观测无法纠正 |
| `occupancy_probability` | double，0.80 | 判占据的阈值 | 调低到 0.6 时单次命中即成障碍 |
| `min_ray_length` | double，0.5 | 最短有效射线，米 | 设为 0 时机器人自身噪点变成障碍 |
| `max_ray_length` | double，5.0 | 最长有效射线，米 | 调大后远处稀疏点把净空判大 |

`resolution` 与 `map_size` 共同决定体素总数：默认 10 m × 10 m × 2 m、0.1 m 得到 100×100×20
= 20 万体素。改成 0.05 m 后是 160 万，距离场与链表的内存同步上涨，这是 ESDF 最主要的成本项。

## 使用指南

最小可运行片段：

```cpp
#include "autonomy/map/esdf/esdf_map.hpp"

using autonomy::map::esdf::EsdfMap;
using autonomy::map::esdf::Options;

Options options;
options.origin = {-5.0, -5.0, -1.0};
options.map_size = {10.0, 10.0, 2.0};
options.resolution = 0.1;
options.min_ray_length = 0.0;   // 默认 0.5 会丢掉短射线

EsdfMap map(options);
map.SetOccupancy(Eigen::Vector3d(0, 0, 0), true);
map.UpdateOccupancy(true);      // log-odds → 增删队列
map.UpdateESDF();               // 24 邻域 BFS

double d = map.GetDistance(Eigen::Vector3d(0.5, 0, 0));
Eigen::Vector3d grad;
map.GetDistanceWithGradient(Eigen::Vector3d(0.5, 0, 0), &grad);
```

三处顺序不能颠倒：先写入观测，再融合占据，最后更新距离场。只调 `SetOccupancy` 不调
`UpdateESDF`，查询返回的是上一次的距离场。

接入真实传感器时用射线接口，一次一帧：

```cpp
map.IntegrateCloud(sensor_origin, points);
map.UpdateOccupancy(false);   // false：局部更新
map.UpdateESDF();
```

`UpdateOccupancy(true)` 表示按全图重置，适合初始化或大范围重定位之后；常规帧用 `false`，
只处理变化区域。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 距离一直是 10000 | 该区域从未更新 | 检查 `SetUpdateRange` 是否覆盖，或 `map_size` 是否包含该点 |
| 障碍出现但距离不变 | 只调了 `UpdateOccupancy` 忘了 `UpdateESDF` | 两者成对调用 |
| 单帧噪声变成障碍 | `occupancy_probability` 过低 | 保持 0.80，让两次命中才判定 |
| 动态物体留下永久残影 | `miss_probability` 过低 | 提高到 0.4 附近 |
| 机器人把自身当成障碍 | `min_ray_length` 为 0 | 设回 0.5 |
| 远处墙面「后退」 | `max_ray_length` 过大 | 降到 5.0 |
| 内存暴涨 | `resolution` 过细或 `map_size` 过大 | 按实际规划范围裁剪 |
| 查询结果跳变 | 查询点跨体素边界，插值权重突变 | 属离散化现象，降低分辨率或对结果做时间滤波 |

## 小结

ESDF 把「到障碍多远」变成可查询的连续量，并用增量更新把代价控制在变化区域。三个参数决定它
能否用：`resolution` 决定精度与内存，两个概率决定障碍出现与消失的快慢，`map_size` 决定视野。
查询时记得 `UpdateOccupancy` 与 `UpdateESDF` 成对出现。
梯度范数接近 1，但方向在两侧等距的位置上由插值决定，沿梯度控制前先确认这一点。

## 延伸阅读

- 代价地图如何用膨胀近似距离：[代价地图](03_costmap2d.md)
- 2.5D 地形与高度：[GridMap 多层栅格](04_grid_map.md)
- 各种地图表示的取舍：[地图表示综述](06_survey.md)
- 执行侧如何用距离场做安全校验：[SanD 执行安全](../09_Control/controller/08_sand_execution_safety.md)
