# RGB-D 探索平台的原生装配

`task_main --native_rgbd_config <yaml>` 将实际 Atlas 定位、RGB-D 观测、地图融合与保存供应者装配到现有 ExplorationTask。TaskServer、Scheduler 和 BT 继续拥有任务及运动调度；平台通过它们已有的公开接口安装供应者。

实现位于 `autonomy/task/exploration/integration/native_rgbd_platform.hpp/.cpp`。实际地图融合位于同目录的 `native_observation_mapper.hpp/.cpp`。所有通信继续使用 automsgs，`autonomy/map` 源码及用户 Task/Planning CMake 保持原有内容。根 CMake 的 NativeObservationMapping 接入文件将任务适配层链接到已有 Atlas、ESDF 和 grid_map 实现。

![七个供应者与账本规则](images/fig_native_rgbd_platform.png)

左边四个是「让任务能看见并理解世界」的供应者，右边三个是「把结果交出去」的。看这张图只需要抓住两点：平台只往公开接口上挂东西，调度权没有转移；账本的前缀必须连续，不能靠计数构造。

## 初始化和数据流

装配顺序固定，某一步的输入无效就停在该步，不进入下一段：

装配阶段只做校验与安装，任何一步输入无效就停在该步：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["CameraInfo / TFMessage"] --> B["校验内参 + tf2 安装链"]
  B --> C["NativeAtlasLocalization<br/>采集时刻位姿"]
  C --> D["首帧健康位姿 → 导航原点"]
  D --> E["ConfigureNativeExploration<br/>标定 / 路由 / processor"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class E process
  class A,B,C,D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

装配完成后，每个观测包按以下路径进入地图与规划：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  F["NativeObservationSource<br/>深度 + 位姿 + 标定"] --> G["processor 复验<br/>传感器代际 + 配置版本"]
  G --> H["mapper<br/>OccupancyGrid + GridMap"]
  H --> I["Session 排入 map/packet"]
  I -->|host_far_planner_server| J["PlannerServer Vista<br/>复用同一 MapReadView"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class G entry
  class F,H,I,J data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```


mapper 复用 `GroundClassifier`、`OccupancyGridMap`、`ESDF`、`Raycast` 与 `grid_map`，输出的 `GridMap` 含 elevation、ceiling 等层。四条不许越界的约定：GT 不参与导航坐标初始化；导航底盘 TF 用显式独立别名；Snapshot 的高度未知值保持 NaN；启用 `host_far_planner_server` 时探索不另建图。

## 融合与保存凭据

平台另发布原生 `measured_coverage_topic` 及其 DiagnosticArray 元数据，数值只从 ExplorationSession 的 CoverageState 构造：

| 值 | 含义 |
|---|---|
| -1 | 没有目标账本要求 |
| 0 | 目标未观察 |
| 中间值 | 按目标面积归一的测量质量 |
| 100 | 同一格子的全部要求（含要求的传感器）均由实际测量确认 |

这些数值不是障碍概率，也不是整屋面积覆盖率，不能交给占用地图插件。元数据绑定 Session、地图世代、几何/覆盖版本及有效观测前缀。

覆盖快照不可变。新证据、要求失效或地图格网变化会建立新投影；已知 free 地图不产生测量质量，未观察的小面积要求不会因平均取整变成 100。这一路输出为 GT 比较提供实际目标账本。完整房间覆盖还需独立空间域要求及实际导航/观测，不能从 frontier 或 surface 目标的完成情况推导。

每个实际传感器包由任务代际、传感器种类和接收序号标识。generation 0 只产生启动几何，不能提供新 Session 的融合前缀。mapper 为接受的任务代际建立独立 ledger；序号 3 已处理而序号 2 缺失时，前缀仍停在 1。等待阶段重投同一输入不重复积分。

map refresh 返回实际映射结果及其连续完成前缀。无法跨过缺失序号，不能用“队列空了”或发布计数构造同步结果。取消保留该请求的关闭记录，迟到重投无法再得到完成结果。该适配层当前不会声称已经完成原始输入重放或整域恢复；这些操作需要真正的数据及范围验证。

save 将实际 OccupancyGrid 和 GridMap 分别写入指定目录的 `<map_name>.occupancy.pb` 与 `<map_name>.grid.pb`，完成文件和目录 fsync 后才返回成功。缺失融合前缀、落盘失败或操作期限已过都会返回失败。失败时可能保留已写入的部分文件，不能把文件存在当成任务保存成功。这里保存的是导航/高度地图；SLAM 后端的因子图或 Atlas 状态保存是其独立接口，不能由这两个文件推导。

MapReader 支持滚动窗口的历史保留策略与完整快照的未知替换策略。mapper 使用完整快照策略：净空失效变为 unknown 时必须撤销旧 free。同一未知 NaN 值不会反复增加几何版本。free 格子仍要求有效地面和净空。

## 配置

autosim 的渲染安装必须与发布 TF 一致。存在 URDF 相机安装时，验证配置不应再用不一致的 `sensor_height` 覆盖渲染高度；v2.78 独立配置去掉该覆盖，让渲染器和安装 TF 都使用实际 URDF 的 0.21 m 高度。验证脚本直接检查实际 Habitat camera_local_offset 与 TF 高度，冲突时拒绝启动定位验证。仅 CameraInfo 相同并不能证明外参正确。

GridMap 另保存 `navigation_state` 层：-1 为高度/可通行性未确认，0 为实际保守导航 free，100 为 occupied。它与二维占用概率不同。已有保存/恢复回归逐格检查该层与实际 MapReadView 的世界位置和状态一致；该层用于追踪地图为何无法产生可执行视点，不能作为预测覆盖证据。

`ray_pixel_stride` 明确控制几何射线工作量。640×480 的完整深度有 307200 个像素；步长 4 只从对应实际像素构造几何射线。完整深度、无效掩码及完整图像的有效比例仍保留给感知/控制，未采样像素没有被编码为自由空间。该采样不能代替控制执行端对完整实时深度的安全验证。

下面的文件路径由实际运行记录生成；CameraInfo/TF 文件需要包含真实发布数据。尺寸、余量、覆盖范围和 controller id 按平台实际配置填写。

```yaml
clock_domain: system
camera_info_file: native-camera-info.pb
tf_static_file: native-tf-static.pb
calibration_revision: 1
depth_topic: /validation/exploration/run/camera/depth/image_raw
camera_info_topic: /validation/exploration/run/camera/camera_info
minimum_depth: 0.1
maximum_depth: 8.0
ray_pixel_stride: 4
atlas_frame: atlas_optical_map
atlas_odometry_topic: /validation/exploration/run/atlas/odometry
atlas_status_topic: /validation/exploration/run/atlas/localization_status
physical_base_frame: base_footprint
navigation_frame: native_exploration_map
navigation_base_frame: native_exploration_base
base_odometry_topic: /validation/exploration/run/native/base_odometry
occupancy_topic: /validation/exploration/run/native/occupancy
grid_topic: /validation/exploration/run/native/grid_map
route_service: /get_plan
planner_id: far_planner
controller_id: policy_controller
validated_sensor_mask: 2
host_far_planner_server: true
region: {min_x: -6.0, min_y: -6.0, max_x: 6.0, max_y: 6.0}
mapping_resolution: 0.15
robot_height: 0.25
robot_radius: 0.105  # autosim Turtlebot3 Burger circumscribed collision radius
vertical_margin: 0.03
horizontal_margin: 0.02
time_budget: 30.0
require_return: false  # enable only when the deployment requires a return leg
require_save: true
map_name: native_rgbd_exploration
map_output_directory: native-mapping
```

validated_sensor_mask 是明确提供的执行模式策略，不能据此声称真实运动验证已经通过。该入口处理 RGB-D-only 的 Atlas 供应者；LiDAR 和双源仍通过通用原生输入及模式接口接入各自实际定位器，不生成替代图像。

## 执行接入和验证状态

实际控制服务需要接收相同导航坐标的底盘位姿、速度、原始深度/DeFM 条件及独立执行许可。`controller_options_file` 可装配原有 ControllerServer，通过原生 IO 读取实际校准反馈，并在独立地图校验后向指定通道写入 TwistStamped。没有该配置时不创建控制器，不替换所请求的插件。控制配置与数据流详见 Control/controller 下的 `09_native_exploration_io`。ControllerServer、SanD、已有 NMPC/MPPI 的实际输入与安全状态机接入以及 DeFM 条件权重仍是完整移动探索验证的必要工作。样条求值与导数继续复用 common/math 的公共 B 样条实现。

验证脚本的 `--task` 和 `--task-start` 使用实际 task 应用、原生 START 和反馈，并在运行时生成上述真实标定配置。即便启动和融合地图输出通过，仍需要实际运动、覆盖账本、GT 比较及任务完成证据。完整验收状态和原始记录集中在本目录的 native exploration 验证文档。

## 连续观测与航向执行

观测输入或覆盖账本的短暂丢失不会无条件取消已经准入的观测目标。当前目标仍处于同一地图/传感世代。原生平台用最新地图重新验证目标足迹后，Session 保留观测阶段、导航请求和已经采集的 dwell 证据，只刷新完成判定使用的版本号。目标真的落入障碍或已知不可通行区时才撤销导航并重选。

native Vista 的只读证据请求与路径请求共用一个客户端。前序请求尚未完成时，新请求在自身超时预算内等待并回收旧 future，不再立即把并发查询当成探索失败。仅用于返程时间估计的后台任务失败也不会撤销正在执行的安全观测目标。

启动观测支持累计 2π 原地旋转，发送给 `/spin` 的目标仍是相对转角，完成校验使用轮询过程中累计的实测绝对转角以及最终航向误差。完成整周旋转后机器人回到启动航向。探索视点分成两步：先用目标点方向作为路径终点航向，使 SanD/MPPI 不必在路径起点完成不可跟踪的大角度掉头；到达位置后，再用同一原生 `/spin` action 原地转向 `required_views` 指定的观察航向。位置到达只校验平移容差，相机朝向由独立旋转结果确认。

路径编码器对任意数量的原生路径点按弧长均匀采样到模型要求的固定点数。此前两点路径会被复制成前后两簇，而不是连续路径；现在模型输入、远端 MPPI 参考和公共 B 样条求值使用一致的几何顺序。

autosim 的 Turtlebot3 验证配置由 `scripts/validate_rgbd_localization.py` 生成，不是手写的。下面是 habitat 的 turtlebot3（`max_angular: 1.0`）下生成的真实值：

```yaml
startup_observation:
  enabled: true            # 由 --startup-observation 决定，不传就是 false
  target_yaw: 6.283185307179586
  time_allowance: 20.0     # max(20, 2π/ω + 8)
  deadline_margin: 3.0
  maximum_position_drift: 0.08
  completion_tolerance: 0.08
  maximum_pose_age: 1.0
  support_radius: 0.8
  support_ring_radius: 1.2
  support_timeout: 3600.0  # 验证脚本放宽到一小时
  minimum_support_cells: 8
```

两个值容易被当成固定常量：`time_allowance` 按转速算出来（2π/1.0+8 ≈ 14.3，下限 20），换一个转得慢的底盘就会变大；`support_timeout` 在结构体里缺省 30 s，验证脚本改成 3600 是为了不让支撑提示提前到期。

不传 `--startup-observation` 时 `enabled` 为 false，整段启动观测不会发生，也不会报错。验证输出里没有 `/spin` 日志时，先查这个开关。`target_yaw` 是该次 `/spin` 的相对转角。原生平台同时累计每次轮询的实测航向增量，要求累计转角达到目标且最终航向回到期望角；仅检查首尾差值无法证明整周扫描真的发生。真实部署应继续使用实测触发间隔、轮速上限和底盘定位漂移配置，不能把 autosim 的数值直接当作硬件证明。

## 小结

RGB-D 探索平台的原生装配有三处容易漏：先建读者与出口再发布任务配置（避免初始化竞争）、`/spin` 要累计实测航向而不是只比首尾、autosim 的数值只能当接口验证。`support_timeout` 与 `minimum_support_cells` 决定地面支撑片是否可用，二者偏松会让无支撑区域被判为可通行。

## 延伸阅读

- 深度与观测输入：[探索任务的多传感器观测入口](../10_Perception/13_multisensor_observation.md)
- 覆盖怎么量：[多传感器室内探索任务](08_multisensor_exploration.md)
- 平台验证记录：[探索原生构建与验证](11_native_exploration_validation.md)

接下来读：[自动回充](18_charging.md)。
