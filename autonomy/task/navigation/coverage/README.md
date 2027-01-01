# Autonomy 完整区域覆盖导航

本模块参考 Open Navigation 的 `opennav_coverage`，固定上游提交为 `c6fbf083d120f3c2ce3635e02caa33b5fa632559`，将规划流水线、路线方法、预标注行模式、BT 节点和覆盖导航适配为 Autonomy C++ / Autolink 实现。移植源码保留 Apache-2.0 许可，见 [LICENSE](LICENSE)。底层使用本仓库 [Fields2Cover](../../../planning/planner/fields2cover/fields2cover.hpp)，相关算法文档见 [Fields2Cover 覆盖规划](../../../../docs/source/03_autonomy/planning/08_coverage_fields2cover.md)。

## 接口与数据流

- `/compute_coverage_path`：`ComputeCoveragePathAction`，输入区域、孔洞、阶段开关及算法模式，输出全路径、条带、转弯、逐状态速度/方向和规划指标。
- `/navigate_complete_coverage`：`NavigateCompleteCoverageAction`，接收覆盖任务，计算覆盖计划、到达起点、分段执行，返回实际控制 Action 终态。任务参与 `TaskScheduler` 的移动互斥和撤销许可。
- `/coverage/plan`：全覆盖路径预览；`/coverage/field`、`/coverage/headland`、`/coverage/swaths` 和 `/coverage/markers`：田地、核心区和作业带调试几何。
- `/coverage/tool_command`、`/coverage/tool_ack`：工具启停与可选确认，按任务 ID 和序号关联。未确认的必需工具命令会中止执行。

`CoverageRequest → Field → Headland / Decomposition → SwathsByCells → Route → checked Path → bounded execution segments → native FollowPath`。

BT 默认顺序为 `ComputeCoveragePath → NavigateToCoverageStart → FollowCoveragePath`，见 [默认树](conf/navigate_complete_coverage.xml)。计算只执行一次；每一段在前一段收到成功终态后才提交。段间保留必要曲线点、方向、作业类型和速度信息，不以均匀抽样删除路径拐弯。

原生 Action 接受的目标必须显式进入 `EXECUTING` 后再发布成功、失败或取消结果。端点保留服务直至已接受的工作完成，客户端取消针对本目标，不调用全局取消。

## 构建

容器工作区 `/workspace/autonomy` 对应宿主机 `/home/quandy/workspace/github/autonomy`。

```bash
cd /workspace/autonomy
source /opt/ros/humble/setup.bash
colcon build --packages-up-to autonomy --cmake-args \
  -DAUTONOMY_BUILD_FIELDS2COVER=ON \
  -DAUTONOMY_BUILD_COVERAGE=ON \
  -DAUTONOMY_BUILD_COVERAGE_TESTS=ON

ctest --test-dir build/autonomy \
  -R '^(task\.coverage.*test|planning\.fields2cover_test)$' --output-on-failure
```

覆盖任务默认不编译，开启时必须同时开启 Fields2Cover。任务程序通过 `--enable_coverage` 启用服务，通过 `--coverage_config` 加载 [运行配置](conf/autosim_coverage.json)。专项覆盖算法测试、实际原生端点测试和底层 Fields2Cover 回归各自注册为 CTest。

## AutoSim 与 AutoViz

[覆盖仿真配置](../../../../autosim/config/scenarios/coverage/open.yaml) 使用可重复的开放区域，发布 `/map`、TF、`/odom` 和 `/gt/pose`。运行配置使用车宽 0.35 m、作业宽 0.8 m、转弯半径 0.4 m、地头 1.2 m；控制配置为 [原生 RPP](conf/coverage_controller.pb.txt)。生产田地和真实机器人需独立配置边界、障碍和实际工具。

```bash
python3 src/autonomy/autonomy/task/navigation/coverage/scripts/demo_runtime.py start
python3 src/autonomy/autonomy/task/navigation/coverage/scripts/demo_runtime.py status
# 仅停止该脚本记录且身份仍一致的进程：
python3 src/autonomy/autonomy/task/navigation/coverage/scripts/demo_runtime.py stop
```

避免同时运行另一套发布相同地图、TF 或速度通道的仿真/导航服务。脚本的 `--headless` 选项只省略 AutoViz。

在 AutoViz 的 **Panels → Navigation → Coverage** 中：

1. 输入外环和孔洞。第一环是作业区域，其余环是排除区域；坐标使用米。
2. 点击 **Preview**，观察区域、地头边界、条带与完整路径。
3. 选择是否先到覆盖起点，点击 **Start**。页面显示覆盖进度和剩余距离。
4. **Cancel coverage** 取消本任务并等待控制动作的终态。暂停/恢复暂不开放，避免重复已完成的工具作业。
5. Run 区固定在面板底部，设置区独立滚动；**Preview**/**Start**/**Cancel** 不会因障碍列表过长而滚出视野。
6. 画障碍物多边形：按 **Ctrl+Alt+O**（或点 **Draw polygon**），
   面板会自动切到 Publish Point 工具；在 3D 视图依次点击至少 3 个点，
   **Enter** 完成，**Esc** 取消。点位实时显示为绿色折线和顶点，
   完成后转为橙色障碍环并进入请求的孔洞列表。
7. 动态障碍：勾选 **Capture from /map** 并设置 **Margin**，
   点 **Refresh** 或等待每秒刷新；占用栅格中的小连通块会转成障碍环，
   静态长墙会按面积阈值跳过。勾选 **Re-plan when obstacles change**
   后，障碍栅格变化会自动触发一次全路径预览。
8. **Robot radius** 控制条带间距，作业宽度等于半径的两倍；
   需要按附件实际扫幅执行时，可在配置文件显式设置 `operation_width`。

默认编辑区域为 `[-3,3] × [-2,2]`，见 [同一请求的文本协议示例](conf/demo_request.pb.txt)。区域坐标可以直接替换为实际地图中可通行的区域。

## 原生客户端与仿真记录

```bash
build/autonomy/bin/task.coverage_client plan \
  src/autonomy/autonomy/task/navigation/coverage/conf/demo_request.pb.txt \
  artifacts/coverage-runtime/plan

build/autonomy/bin/task.coverage_client navigate \
  src/autonomy/autonomy/task/navigation/coverage/conf/demo_request.pb.txt \
  artifacts/coverage-runtime/navigation 120

# 观察 AutoViz 发起的任务，并为仿真工具提供确认：
build/autonomy/bin/task.coverage_client observe \
  src/autonomy/autonomy/task/navigation/coverage/conf/demo_request.pb.txt \
  artifacts/coverage-runtime/gui-run 120
```

客户端记录终态协议、真实 `/gt/pose` 位姿和工具命令时间序列。`navigate` 示例要求工具确认；该客户端提供的确认仅表示仿真工具协议验证，不是实体工具反馈。

## 地图分区

Coverage 支持两种分区来源，并在 AutoViz 用不同颜色块显示：

- **From map**：直接读取订阅的 `/map` 占位栅格。
  `RegionSegmenter::MapSplit` 先清理 1 格宽的墙边碎片，按
  `min_passage_width`（默认 1.4 m）做腐蚀得到房间核心，再按 4 连通回填，
  最后沿栅格角点追踪出**轴对齐**轮廓。门洞窄于该值时两个房间会被分开，
  宽于该值时仍视为同一房间。
- **Split map**：按 `columns × rows` 网格切分工作区包围盒，适合没有地图时调试。

分区之后，每个房间**单独规划**（headland → swaths → route → path），
再按调度顺序拼接成一条全局路径。这样跨房间的转弯不会去穿越墙体。

### 空间查询与距离计算

自由空间轮廓达到 64 个坐标点时，使用 R-tree 按边界框筛选候选边，
随后执行原有的点包含和线段相交判断。较短轮廓直接扫描缓存坐标。
索引只属于当前自由空间几何对象，地图或净空改变后随新对象重新生成。

同一张膨胀栅格的八邻域通行代价对称，房间距离矩阵只计算上三角，
复用本次规划的距离缓冲区。每弹出 1024 个队列项检查一次取消请求。
外部传入的有向代价矩阵仍按原方向计算。

### 房间调度（TSP）

`MapConnector` 把栅格转成"按机器人半径膨胀后的自由空间图"，
用 Dijkstra 求任意两点间的**可通行距离**。房间之间用这个距离矩阵做
开放路线排序，计入起点到首个房间的距离，不要求回到起点。
不超过 12 个可达房间时使用子集动态规划，求给定距离矩阵下的最短访问顺序。
超过 12 个时用最近邻构造初始顺序，最多执行 32 轮有向 2-opt。
若无法找到完整访问顺序，规划返回错误。距离矩阵按房间锚点计算，
实际条带入口、出口和转弯会影响最终行程。

- 相邻房间的连接路径沿自由空间穿过门洞，不再画穿墙直线。
- 距离机器人当前位置不可达的房间会被标记为 sealed，只输出多边形与状态，
  并在 `warnings` 中说明，不会假装已覆盖。
- 结果字段：`regions[]`（含 polygon、覆盖率、swath 数、顺序）与
  `travel_distance`。

请求里的 `swath_spacing` 直接决定相邻清扫带的中心间距，单位米。
面板 **Swath spacing** 默认为 **0.15 m**，范围 0.05–5.0 m，步进 0.01 m；
服务端使用该值生成条带。地图分区的覆盖面积使用配置中的工具宽度计算。
请求指定 `robot_radius` 时，工具宽度按其两倍计算。改变行距不会改变统计用的工具宽度。

### 多圈沿边与异形漏扫区域

地图分区任务在生成下一圈时使用上一圈终点作为接入参考。圈间连接须位于作业区域内。
单圈规划失败时保留已生成的其他圈并返回警告，最终整条路径仍需通过地图检查。
显式指定正数 `headland_passes` 时也会尝试小于 3 平方米的沿边区域。
非矩形漏扫区域会按需尝试沿长边和横向布线，按裁剪后的覆盖面积选取，
覆盖率相近时优先使用较少的条带。

### 覆盖方向与弯道限速

默认方向目标仍为 `NUMBER_MODIFIED`。需要兼顾漏扫与转场时，在请求的
`swath_mode` 中设置 `mode = "BRUTE_FORCE"` 和 `objective = "BALANCED"`，
或在服务配置中设置 `swath_type`。固定角度模式不会搜索方向。

可选 `mode = "ADAPTIVE"`。每个区域先均匀评估 24 个方向，再补充最长的 8 条
边界线（包括孔洞）的平行和垂直方向，合并重复角度，围绕当前最优方向逐级减半细化。
`step_angle` 为弧度，控制局部细化下限。该模式不保证全局最优，覆盖不足时仍会触发
已有的补充角度搜索。横向跨度小于行距时额外尝试居中布线，实际通行仍需通过地图检查。

`BALANCED` 对每个候选方向计算漏扫比例的两倍，加上重复作业比例，再加上作业长度、相邻条带
方向一致的最短直线转场距离与掉头代价之和除以理想作业长度。
评分时按生成顺序分别保留从每条带两端离开的最小代价，保证入口和出口位于不同端点。
该估计不考虑转场障碍物及转弯半径。每次掉头估算为一个行距，
理想作业长度为区域面积除以行距。方向评分采用实际工具宽度。工具宽于行距时，
重复作业比例为目标内各条带扫掠面积之和减去并集面积，再除以目标面积。
条带几何仍按指定行距生成。候选方向需要计算几何覆盖，耗时可能高于默认策略。

服务 JSON 可选以下参数，速度规划约束默认均为 0。

```json
{
  "swath_type": "BALANCED",
  "max_linear_accel": 0.4,
  "max_linear_decel": 0.6,
  "max_angular_accel": 0.8,
  "merge_speed_segments": true,
  "max_angular_speed": 0.8,
  "max_lateral_accel": 0.5
}
```

角速度单位为 rad/s，横向加速度单位为 m/s²。规划器用相邻运动段的航向差
除以较短段长估算曲率，取已有速度与两项限速中的最小值。原地旋转、换向和
零长度标记不参与计算。地图模式下，跨房间转场也会写入全局执行状态和逐点速度。
`max_linear_accel` 与 `max_linear_decel` 单位为 m/s²，须同时为正或同时为零。
启用后按路径状态执行前向加速、反向制动计算，保留较低的工具作业限速。
主路线、规划转场和补扫条带使用相同的规划约束。实时连接路径使用巡航速度上限。

清扫下发的 `FollowPathAction::Goal` 携带分段线速度上限及已配置的角速度和横向加速度上限。
控制服务按同一比例缩放平面速度与偏航角速度，保持方向与转弯半径。
须同步更新消息和控制服务，旧控制服务可能忽略新增字段。未设置上限的其他导航目标保持原行为。
控制器还可根据上一条发布指令与名义控制周期，限制线速度和偏航角速度幅值的增加。
线速度增量使用 `max_linear_accel`，角速度增量使用 `max_angular_accel`（rad/s²，默认 0）。
换向时不会沿用反方向的速度。该限制不延迟减速和停车，不保证实际底盘加速度或制动距离。

`merge_speed_segments` 默认关闭。开启后，在位姿数上限内合并几何连续、工具状态、
转场类型及驾驶方向一致的相邻速度段，整段按最低速度上限执行。
这样可减少速度变化引起的动作切换，但可能增加慢速行驶距离。停车标记、原地旋转和
换向仍会切分动作。切换此选项后需新建任务，不能沿用不同分段策略生成的断点。

### 多房间补扫

对带有 `map` 且开启 `generate_regions` 的请求，设置
`enable_supplemental_pass = true` 可在每个可达房间离开前尝试一轮补扫。
默认不开启。仅多边形请求开启该选项会返回 `INVALID_REQUEST`。

`min_gap_area` 默认值为 0.01 平方米。先用机器人中心可达区域裁剪漏扫区，
再按每个剩余分块的面积过滤。窄带取中心线，较宽的区域按工具宽度生成条带。
每条候选线先尝试较近的一端，再尝试另一端。直接转弯无法满足约束时跳过该条带。
若扩展路径导出检查失败，保留原房间路径并在 `warnings` 中记录原因。

查看 `regions[]` 中的 `initial_coverage` 和 `coverage` 比较补扫前后的规划覆盖率。
`supplemental_swaths` 是已追加的条带数，`uncovered_area` 是剩余面积，单位为平方米。
被过滤或不可达的区域仍计入剩余面积。统计值来自规划轨迹，未接入实际清扫反馈。

### 弓字形掉头

每个房间的清扫带按行铺满整间，行与行之间用**半圆掉头**连接，形态与常见扫地机的弓字形清扫图一致：

- 条带在整间多边形上生成（不再先内缩 1.2 m 的 headland），两端各缩进 0.12 m，
  正好留出半圆掉头的空间，条带端部因此是圆角过渡而不是直角折返。
- 掉头半径取相邻两条带的间距的一半（0.15 m 行距对应 0.075 m 半径），
  弧段按 0.01 m 采样成折线，两个绕行方向都会尝试，取留在房间内的那一条。
- 只有弦长不超过 0.9 m 时才画半圆，避免出现大半径圆弧。跨条带的接缝先做直线
  可行性检查：线段全程落在房间自由空间内就直接连；落在凹多边形缺口里时，在房间
  自由空间上以 0.05 m 八邻域栅格跑 Dijkstra，再做可见性简化，得到沿墙折线，
  因此不会出现穿过墙体的斜线。
- 条带先按最近端点贪心排序，再用 2-opt 消除长距离回跳，保证相邻条带首尾相接；
  否则同一行被拆成左右两段时会出现 4 m 以上的跳转，只能退化成原地转向。
- 房间轮廓填充率不低于 70% 时直接取包围盒矩形，行端保持整齐；低于该值保留追踪出的轮廓。
- 结果里会写一条统计告警，例如 sweep turns: 256 arc, 0 pivot, 2 link，
  分别表示圆弧掉头、因空间不足退化的原地转向、以及跨条带切换（直线或沿墙折线）
  的数量。12 房间 0.15 m 行距的实测结果是 256 / 0 / 2，核心覆盖率 99.8%。


### 房间内不可行时的降级

小房间放不下 headland 带或有界曲率转弯时，按顺序降级：

1. headland 把整个房间吃掉 → 放弃 headland，扫全房间；
2. 生成的转弯弧线越出房间（`ValidPath` 校验失败）→ 改成每段一个状态、
   段间原地转向的回退路径，保证所有位姿都落在房间内。

所有这些降级都会写进 `warnings`，不会静默改变行为。

### 执行

**Clean all rooms** 逐个房间下发 `navigate_complete_coverage`：每个请求只带该房间的多边形，
`generate_regions=false`、`generate_headland=false`，一个房间完成后自动进入下一个，
面板显示当前房间与整体进度。

### 保存进度和中断续扫

在服务 JSON 中将 `checkpoint_directory` 设为可信的本地可写目录。默认留空，
不保存进度。每个任务使用独立子目录，任务 ID 仅使用英文字母、数字、下划线和
连字符，最长 128 字符。由调度器保证同一任务串行执行。

1. 首次发送 `NavigateCompleteCoverageAction.Goal` 时设置 `save_progress = true`。
   使用新的 `task_id`，已有目录不会被覆盖。
2. 任务中断后，保留原任务 ID、客户端、地图和规划请求，改为
   `save_progress = false`、`resume_from_checkpoint = true`。两项不能同时开启。
3. 服务重新规划并核对请求、路径状态和分段设置。若不匹配，使用新任务重新规划。
   若匹配，服务根据实时位置前往第一个未确认分段，即使原请求关闭了起点导航。
   已完成的主路径不会重发。启用实测补扫时，仍会评估剩余区域。

`plan.bin` 保存校验材料，包含地图和任务信息。`progress` 在分段成功后通过
同目录重命名更新。启用轨迹跟踪后，每新增约 1 米实测里程尝试异步更新
`pending.pb`。上次写入仍在进行时跳过本次周期，停止时等待并同步保存最新轨迹。
长轨迹按 256 个状态分块，先写入固定的 `pending-<累计状态数>.pb`，再通过
`pending.pb` 发布块范围和最后 1 到 256 个可更新状态。恢复时只读取已发布的块，
缺块或块序号不符会拒绝恢复。成功提交分段后，后续分段复用相同文件名。
可读取旧版单文件快照。旧程序无法恢复已分块的快照，请保留整个任务目录。
文件写入后执行 `fsync`，重命名后同步父目录。快照不推进成功游标。
重启时逐次校验各次执行的连续轨迹，仅对匹配当前分段的前进直线作业保留重叠续扫。
其他情况从段首重走。反馈中的剩余距离不作为恢复依据。
当前分段规则对应 v2 格式，旧版 v1 断点需使用新任务 ID 重新规划。
此机制不保证断电后的磁盘持久性，也不启用调度器的原地暂停接口。

底层调用方若另有可信的条带内进度，可调用 `PlanResumeWithinSwath`。
偏移量从原条带起点沿作业方向累计，单位米，范围为零到条带长度（不含末端）。
已到末端时使用下一条带索引。

### 作业轨迹观测

同时开启 `track_work` 和 `tool_required`，确保规划坐标系到 `base_link` 的
定位变换带有有效时间戳。工具确认且导航动作被接受后才采样。开启前的缓存位姿、
超过 0.5 秒的采样间隔、定位突跳和工具关闭区间不会被连成作业轨迹。

- `completed_work_distance` 统计成功分段的计划作业长度，包含恢复前已确认的分段。
- `observed_work_distance` 和 `work_trace_breaks` 统计本次执行的观测里程和定位中断。
- 反馈中的 `estimated_covered_area` 为本次执行的栅格去重面积（平方米），恢复后从零开始。
  `coverage_grid_resolution` 为实际格边长（米），默认 0.05，长边超过 4096 格时自动增大。
  仅统计工具扫过且格心位于目标内的栅格，细小区域可能存在采样误差。最终报告仍采用几何计算。
- `observed_covered_area` 用本次观测轨迹和工具宽度估算目标内的扫掠面积（平方米）。
  缺少连续样本时该字段未设置，可查看 `observation_error`。该字段仅统计本次执行。
- `cumulative_observed_area` 合并本次观测和恢复时读到的已提交和待提交观测，重叠面积只计一次。
  同时启用保存进度和轨迹跟踪后，服务先写入每段新增的 `work-N.pb`，再更新进度。
  与游标匹配的快照参与恢复，已合并到成功分段的旧快照会被忽略。快照损坏时拒绝恢复。
  轨迹文件含位置数据，应随任务断点一起管理。

### 动态障碍检查与转场绕行

在导航目标中开启 `dynamic_replanning`，默认关闭。服务在每个分段下发前异步调用
`/is_path_valid`，使用导航客户端的代价阈值 254，未知栅格按可通行处理。
启用该选项时，客户端和规划服务需同时支持严格校验。未下发时检查整段，运动中从最接近
机器人位置的采样点向前检查，不跳过近场 1 米。通过后至少间隔 250 毫秒再检查。
定位不可用、坐标系不匹配、服务未确认严格校验或查询超时（1 秒）时中止任务。
检查范围是路径采样点，控制器仍需负责即时避障。

起点接近、转场绕行、条带后段接近和返回续扫点使用后台规划。单个任务同时只等待
一个规划请求，等待期间继续发布反馈。请求发出后按 5 秒期限检查规划和地图校验，
超期终止任务。等待规划服务上线仍受任务总超时约束。取消只通知本任务的规划请求。
返回路径必须匹配当前分段和目标坐标系，终点距离目标不超过 0.10 米。
起点接近和作业段重新定位结束后，还需用实时位姿确认距离误差不超过 0.10 米、
航向误差不超过 0.10 弧度。起点未确认则终止，主线未到位则重新接近，提前补扫
未到位则保留欠扫记录并返回主线。
地图分区任务还会检查路径是否穿越原地图禁区。开启动态重规划后，每段下发前仍需通过
最新的严格路径检查。同步服务调用可能推迟后台线程退出，5 秒期限不保证线程已退出。

地图分区的前进直线作业段在下发前受阻时，按首个受阻采样点切出前段。
基础退让距离取机器人半径与车宽一半的较大值。可选导航参数 `braking_deceleration`
为制动减速度的正值（米/秒²）。设置后，前段额外预留 `1.25 × v + v² / (2a)` 米，
其中 v 是分段计划速度的绝对值，1.25 秒为复查间隔加服务超时。实际停车能力仍由控制器保障。
前段不足一个退让距离时不切分。后段起点按基础退让距离选择。
前段单独复查通过后才下发，成功后保留交界点并重新检查剩余路径。
整段完成前不推进断点游标。持续受阻的剩余段沿用延迟或等待策略。

运动中受阻时取消当前动作并关闭工具。地图分区任务最多等待 3 秒确认旧动作结束，
随后按重试间隔尝试返回续扫点。接近起点期间或非地图分区任务受阻时中止。
开启 `track_work` 后，仅对连续、沿作业方向前进的直线实测轨迹裁剪已扫前缀，
保留 5 厘米与工具宽度四分之一中的较小值作为重叠。定位异常时重走该段。
分段成功后才结算距离并推进游标。

跟踪结果 `remaining_work_wkt` 表示扣除历史已保存轨迹和本次实测轨迹后的剩余区域。
地图分区任务成功且启用 `enable_supplemental_pass` 时，`observed_gap_candidates`
提供通过原始膨胀地图和禁区检查的未排序补扫条带。结果中的候选是最终残余区域的诊断信息，不会直接下发。

### 实测漏扫自动补扫

导航目标的 `recover_observed_gaps` 默认关闭。启用时要求地图分区任务同时开启
`enable_supplemental_pass`、`track_work`、`tool_required` 和 `dynamic_replanning`。
主路径及延迟作业完成后，按历史与本次实测轨迹的并集计算漏扫区域。
每次调用最多补扫一轮，选择至多 64 条通过静态检查的条带。
按预计新增覆盖面积除以条带长度与直线接近距离之和排序，同分时优先接近距离较短的条带。
每选一条就从临时剩余区域扣除该条带的扫掠范围，跳过无新增覆盖的候选。
该排序不预测实际绕行长度，也不更改实测覆盖记录。
每条开始前检查实时位姿，必要时关闭工具转场，到位后再执行。实时检查和任务总超时继续生效。
无有效观测时返回错误。不可达转场可能等待到任务超时。未处理区域保留在最终报告中。

补扫期间反馈阶段为 `recovery`，受阻时为 `blocked`。新增路径会使总进度重新计算。
`completed_segments` 包含补扫分段，`completed_recovery_segments` 单独记录其中的补扫数量。
补扫每完成一个分段就同步保存累计观测，不改变原任务游标。恢复时重新计算剩余区域，
未落盘的轨迹可能重复清扫。实时栅格和补扫计数仅统计本次执行。

受阻时反馈阶段为 `blocked`。地图分区任务的前进转场段可调用导航规划器绕行到原终点。
候选路径必须通过原始膨胀地图和操作员禁区检查，拆分后各段还会复查实时地图。
绕行全程关闭工具，所有绕行分段成功后才推进一次原任务进度。
连续受阻且不能绕行时按 1、2、4 秒间隔复查，之后保持 4 秒，任一分段成功后恢复 1 秒。
等待持续到放行、取消或任务超时。

### 延迟受阻作业与返回补扫

地图分区任务可同时开启 `dynamic_replanning` 和 `defer_blocked_work`。
后者默认关闭。只有前进作业段可以延迟，且必须先找到通往下一段起点的合规路径。
转场时关闭工具，不增加已完成作业里程。反馈字段 `pending_deferred_segments`
表示尚待返回执行的分段数。

当主路线前进直线段无法继续提取前段时，先等待一次复查。若同一分段的全部受阻索引连续两次一致，
从最后一个受阻采样点之后留出退让距离，再尝试关工具绕行到剩余后段起点。
到位后复核位置、朝向和整条后段。后段完成后只缩短待扫路径，保留交界点和原任务游标。
重新接近缺口并复查，放行后清扫缺口，否则按原有规则延迟或等待。
若绕行失败、后段再次受阻或未到达起点，同一受阻区间冷却 8 秒，期间仍可延迟作业。
冷却后须通过新一次检查才能再次评估绕行。区间改变或放行后清除旧判断。
返回待扫起点的连接路径受阻时，退避后从实时位姿重新规划连接路径。
后段的实测轨迹参与覆盖统计，不作为前段续扫依据。跨进程恢复时后段可能重扫。

连续受阻的作业段可共用一次绕行。前瞻检查共用 1 秒时限，只有实时检查确认入口受阻的相邻前进作业段才可加入。
主路线每完成一段，若仍有主线任务，先复查最早延迟的作业段。放行后关闭工具转场，到位后再次校验。
补扫成功才移除队首并提交完成数量。若转场不可行或再次受阻，保留欠扫记录并返回主路线。
中断补扫后，当前进程可依据连续实测轨迹缩短欠扫段。重启时可能重扫，补扫轨迹不会裁剪主线段。
主路线结束后，按原始顺序返回剩余延迟段的起点，重新检查实时地图并执行。
最后一段、返回补扫时仍受阻的段，以及找不到绕行路径的段均保留等待策略，
直到放行、取消或超时。延迟队列与完成数量一起写入断点。若在绕行途中中断，
恢复时从最近一次成功提交的分段边界重新判断，不会把绕行当作已清扫。

## 模式与适配范围

- 地头：`CONSTANT`；可关闭地头生成，可选择单圈、同心多圈，以及先/后覆盖地头。
- 扫地半径：`robot_radius`（米）决定条带间距，作业宽度等于半径的两倍；
  配置文件、任务请求和 AutoViz 的 **Robot radius** 均可设置。
  显式 `operation_width` 可覆盖为附件实际扫幅。
- 分解：`NONE`、`TRAPEZOIDAL`、`BOUSTROPHEDON`。忽略沿边界的数值退化射线，保留有效组件；共享边界可预留通行带。
- 条带：`BRUTE_FORCE`、`ADAPTIVE`、`SET_ANGLE`，目标为 `LENGTH`、`NUMBER`、`NUMBER_MODIFIED`、`COVERAGE`、`BALANCED`。
- 路线：`BOUSTROPHEDON`、`SNAKE`、`SPIRAL`、`CUSTOM`、`TSP`。`CUSTOM` 要求单区域的完整排列；起终点指定用于 TSP。
- 转弯：`DUBIN`、`REEDS_SHEPP`，配合 `DISCONTINUOUS` / `CONTINUOUS`。
- 预标注行：`CENTER`、`OFFSET`、`ROWSARESWATHS`，支持按 ID 跳过行。

本地 TSP 名称映射到原生 Fields2Cover 的贪心与限时 2-opt 路线算法，不链接 OR-Tools，不承诺全局最优。路径连接使用原始田地和孔洞进行约束验证，并保留有界曲率搜索；不会沿用上游中的无约束方角连接。

默认执行配置拒绝倒车。要执行 Reeds–Shepp，必须同时配置支持倒车的控制器和 `controller_supports_reverse`；仅选择转弯算法不会改变底盘能力。原生 FollowPath 控制器使用其速度限制，路径中的名义速度及工具段信息仍保留。

GPS 规划仅支持本地坐标后端明确识别的 EPSG:4326/4258 与 UTM 转换，执行要求 Cartesian 请求。连续曲率候选无效时，本地库没有连续曲率约束搜索替代，会返回明确错误。实际全车体包络、动态障碍与工具扫掠需要应用层验收。

原生执行把每个覆盖状态按不超过 0.25 m 的纵向间距展开为 transport pose，局部代价地图裁剪始终保留至少两个位姿，因此两点长路径不会退化为单点位姿。差速底盘遇到路径反方向（相差约 180°）时锁定同一转向，避免 atan2 在 ±π 接缝反复切换而造成原地来回摆动。

## 性能基准与异常恢复验收

在包含测试可执行文件的目录运行以下命令。默认的压力测试逐个运行常规地图各一次。
指定用例名和 1 到 1000 的采样次数可单独复测。筛选未命中时进程返回 2。

```sh
./task.coverage_stress_test rooms_4x4_tight 20
./task.coverage_stress_test maze 20
./task.coverage_stress_test large_connector 20
COVERAGE_TEST_FILTER=checkpoint_rejects ./task.coverage_test
COVERAGE_TEST_FILTER=intermittent_obstacles ./task.coverage_test
```

多次采样时额外预热一次。每轮都校验结果，预热不计入 P50、P95 和最大耗时。
常规地图统计单次规划调用，排除构图输入准备、输出检查和文件导出。
`large_connector` 单独统计 1024 × 1024 栅格上的 A* 转场搜索，使用无膨胀的单格通道，
用 Dijkstra 距离校验最短路并逐段检查碰撞。两种计时范围应分别比较。
同一设备上固定编译选项、地图、采样次数和负载，记录版本、耗时、CPU 与峰值常驻内存。
可用 `./task.coverage_stress_test maze 1000` 在同一进程重复规划，观察以下指标。

| 输出 | 统计范围 |
| --- | --- |
| `mean_cpu_ms` | 每轮规划期间进程所有线程的平均用户态与内核态 CPU 时间之和 |
| `cpu_cores` | 累计 CPU 时间除以累计规划墙钟时间，1 表示平均占用一个逻辑核 |
| `rss_mib` | 释放上一轮结果后采样的进程常驻内存，单位 MiB。多轮时从预热后开始记录，读取失败显示 unavailable |
| `peak_rss_mib` | 进程启动以来的峰值常驻内存，包含输入准备、预热、校验和先前用例 |

比较峰值时每个用例单独启动进程。观察常驻内存是否趋于稳定时，按 `completed` 对齐采样点。
内存分配器可能保留已释放的页面，单次增长不能证明存在泄漏。

断点测试通过占用临时文件路径模拟写入失败，检查重启时仍使用已发布的快照与游标。
动态障碍测试验证连续确认逻辑。现场验收还需记录反复遮挡时的停车与恢复轨迹、
真实掉电后的续扫位置，以及长时间运行时的漏扫、重复清扫和资源占用。
规划覆盖率与实测覆盖率应分别记录。

## 文件职责

每个手写 C++ 类位于独立类文件；生成协议代码与框架要求的回调命名保持兼容。

- `robot_params`、`headland_generator`、`decomp_generator`、`swath_generator`、`route_generator`、`path_generator`：独立阶段。
- `route_method`、`swath_order_method`、`tsp_route_method`、`route_geometry`：上游路线方法与区域拼接。
- `coverage_server`：流水线；`coverage_visualizer`：调试几何；`action_endpoint` / `action_endpoint_state`：原生端点及交接生命周期。
- `native_execution`、`path_segments`、`segment`：执行与无损分段；`coverage_navigator`：任务、BT 与调度；`runtime`：通信组合。
- `bt/`：状态节点、取消节点与工厂注册；`proto/coverage.proto`：原生请求与结果。
- `tests/`：算法、模式、几何、BT，以及真正的端点成功/失败/取消交付测试。

命名采用 Google C++ 规范，注释采用 Doxygen；Protobuf 生成访问器和 BehaviorTree.CPP 覆盖函数保留框架要求的名称。
