# FAR Planner (Native)

基于 CMU FAR 可见图算法的原生全局规划器，不依赖 ROS，复用 Autonomy Costmap、
`autonomy/common/navigation`、Autolink 和 `automsgs`。

## 快速入口

| 需求 | 文件 |
| --- | --- |
| 插件契约与配置 | [`far_planner.hpp`](far_planner.hpp) |
| 图更新流水线 | [`graph_updater.hpp`](graph_updater.hpp) |
| 路线搜索 | [`graph_planner.hpp`](graph_planner.hpp) |
| 工程化/性能/复用说明 | [`FAR_ENGINEERING.md`](FAR_ENGINEERING.md) |
| FAR 逐模块对齐矩阵 | [`FAR_ALIGNMENT.md`](FAR_ALIGNMENT.md) |
| 兼容层与调参 | [`FAR_COMPATIBILITY.md`](FAR_COMPATIBILITY.md) |
| 增量/凸包渲染 | [`render_far_incremental.py`](../../../../autosim/scripts/render_far_incremental.py) |

上层使用与调参见 [Far Planner](../../../../docs/source/03_autonomy/planning/06_far_planner.md)。

## 架构

```text
Costmap / MapViewSource
          │
          ▼
    FarPlanner (GlobalPlanner plugin)
          │  immutable MapReadView + evidence
          ▼
    FarRoutePlanner (single graph owner, COW snapshot)
          │
          ├── ScanHandler ── 3D LiDAR / RGB-D PointCloud2 + TF
          ├── TerrainPlanner ── 2.5D/3D corridor gate
          ├── GraphUpdater
          │     polygons → nodes → surfaces → affected edges
          │     → new edges → votes → TopTwo → publish
          └── GraphPlanner
                start anchor → goal adjust → momentum
                → A* → goal votes → attempted / grid fallback
          │
          ▼
    Path / GetPlan / MarkerArray
```

核心边界：

- `FarPlanner` 只处理契约、配置版本、来源证据和最终路径提交。
- `GraphUpdater` 是唯一图所有者；查询只看发布后的不可变快照。
- `EdgeAdmission` 是边准入的唯一策略点；几何、轮廓、地形、投票不散落在搜索代码。
- 执行安全不由本规划器认证；`execution_verified` 始终为 false。

## 构建与测试

不修改 CMake；沿用现有构建树：

```bash
cd /workspace/autonomy/build/autonomy
cmake --build . --target autonomy_planning \
  autonomy_far_incremental_graph_test autonomy_native_far_planner_test \
  autonomy_far_server_test autonomy_native_route_service_test -j 6

./bin/autonomy_far_incremental_graph_test
./bin/autonomy_native_far_planner_test
./bin/autonomy_far_server_test
./bin/autonomy_native_route_service_test
```

当前结果：**54/54 通过**（35 graph + 8 planner + 2 server + 9 route service）。

## AutoSim 3D LiDAR 验证

```bash
python3 src/autonomy/autosim/scripts/validate_vista_lidar.py \
  --config src/autonomy/autosim/config/scenarios/coverage/vista_lidar.yaml \
  --out artifacts/far_planner_final
```

增量增长和轮廓凸包用单独的回放工具生成：

```bash
python3 src/autonomy/autosim/scripts/render_far_incremental.py \
  --config src/autonomy/autosim/config/scenarios/coverage/vista_lidar.yaml \
  --binary build/autonomy/bin/autonomy_native_far_planner_test \
  --checkpoints 8,24,60,120,141 \
  --out artifacts/far_planner_incremental
```

输出 `far_planner_incremental.png`、`far_planner_incremental.gif` 和逐帧 graph/map。
Autoviz 侧同时发布 `far_planner_convex_hulls`（橙色轮廓）和
`far_planner_convex_hull_fill`（半透明填充）；`far_planner_convex_hulls` 只画实心障碍
轮廓，房间边界 ring 不填充，避免整张地图被染色。

本轮使用 `random_room` 的 360×16、12 m 3D LiDAR 后端；当前镜像未安装
Habitat-Sim，运行的是 autosim `fake` backend。传感器噪声、点云通道、地图投影和
原生规划接口与 Habitat 配置一致，Habitat 配置仍保留。

最终一轮实际采集/规划结果：

| 指标 | 值 |
| --- | ---: |
| LiDAR | 141 帧 / 118,034 点 / 180x180 @ 0.1 m |
| 默认图 | 381 顶点 / 113 轮廓 / 7,058 保留边 / 736 valid |
| 默认路径 | 11.7547 m / 3 点 / 4 ms |
| 图更新 | 中位数 140 ms，最大 159 ms（10 次全量构建） |
| Topology parity | 395 顶点 / 5,020 边 / 706 valid / 115 轮廓边 |
| 近目标 / 5.6 m / 12.1 m | 1.13137 m 成功 / 无路 / 无路 |

图更新和查询已分开记录为 `update_ms` 与 `elapsed_ms`，可用于 CPU/延迟回归。

## 论文/视频效果对照

参考视频：

- `https://www.bilibili.com/video/BV1ig411T7hJ/`（tunnel，全局可见图）
- `https://www.bilibili.com/video/BV1wg411M78B/`（FAR，已知/未知环境规划）

对应结果图（本地 `workspace/Opt/far_planner_results/`）：

- `far_planner_video_style.png`：黑底点云 + 青绿色可见图 + 紫蓝路径 + 黄色 dead-end + `Speed x16`。
- `far_planner_3d_trajectory.png`：3D LiDAR 点云 + 探索轨迹 + 起终点/dead-end。
- `far_planner_paper_method_and_graph.png`：3D 点云 + 2D 可见图双面板。
- `far_planner_paper_figure.png`：地图/可见图/局部放大三联图。
- `far_planner_incremental.png` / `.gif`：10→142 帧的图增长四联图，橙色轮廓凸包、青色探索包络。
- `far_planner_hulls.png`：最终图的凸包叠加。

这些图使用 AutoSim 实际 LiDAR 点和当前规划器的图/路径，不是手绘示意图。

## 对齐范围与已知边界

已对齐：轮廓/墙面方向、凸凹/柱体分类、边投票、近远集与粘性激活、局部邻域重连、
A*、凹点路径省略、轨迹走廊、目标重投影、起终点直连、地形走廊、internav、
图交换、动态障碍、attempted/grid fallback。

仍然是原生适配：

1. FAR 的 `is_active/is_covered/is_finalized`、近远集和邻域重连已按状态语义移植；
   `ReEvaluateCorner` 的逐节点清除投票已移植，RANSAC 表面方向池由精确多边形凸凹
   分类替代。
2. 多机器人图的导出、按位置合并和重复交换已实现；ROS `graph_msger` 传输周期由
   任务层 Autolink 承担。
3. FAR 的 PCL MapHandler 动态障碍衰减由 Costmap/ScanHandler overlay 替代。
4. RViz 插件由 Autoviz MarkerArray 替代；无 ROS 运行。
5. 默认明确区分原生模式与 `--topology-filter` FAR 行为对照模式。

详见 [`FAR_ENGINEERING.md`](FAR_ENGINEERING.md) 和
[`FAR_ALIGNMENT.md`](FAR_ALIGNMENT.md)。
