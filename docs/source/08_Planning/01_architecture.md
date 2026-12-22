# 规划架构

规划是一个进程、一个服务器、一组插件。本页说明服务器做了什么、插件如何被调用、以及
路径在输出前经过哪些处理。

## 组件结构

```text
autonomy.planning
 ├── 规划服务器      接收请求、校验、选择插件
 ├── 全局代价地图    静态层 + 障碍层 + 膨胀层 + 降噪层
 ├── 规划插件        按 id 选择（NavFn / Dijkstra / Theta* / TARE / FAR）
 └── 平滑动作        /smooth_path 显式触发，GetPlan 不调用
```

前三个部件的顺序即处理顺序：请求进来先查地图，再调规划器；平滑不在 GetPlan 链上。

![一次 GetPlan 的完整路径：五步都止于插件返回，平滑走独立动作](images/fig_plan_datapath.png)

左边五步就是上表展开后的样子。注意第五步「返回」的语义：失败时抛 `PlannerException`，
不会返回一条空路径——调用方不需要自己判断「空等于失败」。

## 数据流：请求路径

| 步骤 | 内容 | 失败表现 |
|---|---|---|
| 校验 | 起点终点是否在地图内 | 立即返回失败 |
| 取快照 | 复制代价地图 | 地图更新时仍可规划 |
| 调插件 | 交给选定的规划器 | 超时或返回空路径 |
| 返回 | 输出插件原始路径 | 失败抛 `PlannerException` |

第三步是唯一可能耗时的步骤，其余都是常数时间或线性扫描。

## 插件选择

| 层 | 决定 | 变更成本 |
|---|---|---|
| 配置 `default_planner_id` | 默认规划器 | 改一行 |
| 请求参数 | 单次覆盖 | 不改配置 |

单次覆盖用于对比实验：同一份配置下，可以为一次请求指定别的规划器。这也意味着「行为
不一致」可能来自请求参数，而不是配置。

默认值本身也分入口：单起规划服务时是 `navfn_planner`，导航任务与自动探索是 `far_planner`。
三处分别写在 `planning/conf/planner.pb.txt`、`task/conf/navigator.pb.txt` 与
`system/conf/exploration.pb.txt`。排查「同一个目标换个入口就绕路」时，先比这三行。

## 代价地图

全局代价地图按 `plugins` 列表顺序叠加；列表为空时代码回落到三层默认：

| 层 | 作用 | 不在列表里的后果 |
|---|---|---|
| `static_layer` | 地图文件给出的墙体 | 路径穿墙 |
| `obstacle_layer` | 传感器观测 | 不考虑动态障碍 |
| `inflation_layer` | 距离衰减代价 | 路径贴墙 |
| `denoise_layer` | 去除细碎噪点 | 孤立噪点导致路径绕行 |

整机预设 `autonomy.pb.txt` 只登记前三层；文件里虽写了 `denoise_layer` 配置块，
没进 `plugins` 就不加载。要启用降噪，在列表里加一行 `plugins: "denoise_layer"` 即可。
降噪过度会删掉真实薄墙。

另有两层同样按需挂载：`voxel_layer` 处理三维点云的体素占据，`range_sensor_layer`
把超声波或红外测距转成代价。

## 平滑与简化不在 GetPlan 里

GetPlan 只返回插件搜出的原始路径。`auto_smooth_after_plan`、`auto_smooth_duration` 与
`path_simplify_epsilon` 都没有读取点：写进配置不会触发平滑或简化。

需要平滑时调 `/smooth_path`，实现固定为 `SimpleSmoother`，可调 `w_data`、
`w_smooth`、`max_iterations` 与 `refinement_num`。`smoother_plugins` 也不参与加载。

## 与代价地图的关系

规划只读代价地图，不写入。地图更新由地图域负责，规划在其快照上工作。这条分工避免了
「规划改地图」这类难以复现的问题。

## 线程

| 线程 | 职责 |
|---|---|
| 主线程 | 生命周期 |
| 规划线程 | 执行搜索 |
| 回调线程 | 接收地图与位姿 |
| 发布线程 | 输出路径 |

搜索在大图上可能持续数十毫秒，必须与回调分离，否则会推迟地图更新，形成「规划越慢、
地图越旧」的正反馈。

## 源码地图

| 想看 | 路径 |
|---|---|
| 进程入口 | `autonomy/planning/planning_main.cpp` |
| 服务器 | `autonomy/planning/planner_server.*` |
| 插件目录 | `autonomy/planning/planner/` |
| 默认配置 | `autonomy/planning/conf/planner.pb.txt` |
| 动作与服务 | `planner_autolink_actions.cpp`、`planner_route_service.cpp` |

## 小结

规划架构是「服务器 + 四层地图 + 插件 + 后处理」。请求五步中只有搜索耗时，后处理默认
保守，地图只读。

## 延伸阅读

- 算法对照：[规划器总览](02_planner_algorithms.md)
- 代价地图细节：[地图章节的代价地图](../07_Map/03_costmap2d.md)
- 控制如何消费路径：[控制章节](../09_Control/00_guide.md)
