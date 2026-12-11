# 任务配置

任务的配置分三层：`navigator.pb.txt`（插件与阈值）、`conf/behavior_tree/*.xml`（流程）、
`docks.yaml`（站点）。三者由不同的读者解析，改错的表现也各不相同。

![三层配置与充电控制律](images/fig_task_conf_layers.png)

左边三层各自的文件名与读者；右边是 `charging.pb.txt` 里那组增益最终喂进去的闭式控制律——
想判断某个增益该调大还是调小，得先看它在律里的位置。

## 三层各管什么

| 层 | 文件 | 读者 | 改了会怎样 |
|---|---|---|---|
| 阈值与插件 | `task/conf/navigator.pb.txt` | 导航器、BT 加载器 | 重载任务进程才生效 |
| 流程 | `task/conf/behavior_tree/<域>/*.xml` | BT 解析器 | 按文件名找，改名字等于换树 |
| 站点 | `task/conf/docks.yaml` | 充电任务 | 桩位变了就要改，否则回充去错点 |

`behavior_tree_file` 的路径是**相对 `task/conf/`** 解析的，写绝对路径反而找不到。

## 导航器参数

`navigator.pb.txt` 的关键项：

| 键 | 值 | 作用 | 调错的后果 |
|---|---|---|---|
| `global_frame` / `robot_base_frame` | `map` / `base_link` | 坐标系 | 与规划/控制不一致时 TF 查不到 |
| `default_planner_id` | `far_planner` | 默认规划器 | 写错时插件工厂选不到，任务失败 |
| `default_controller_id` | `policy_controller` | 默认控制器 | 同上 |
| `default_goal_checker_id` | `goal_checker`（不生效） | 默认到达判定 | ControllerServer 硬编码 `goal_checker`，改了没用 |
| `default_smoother_id` | `simple_smoother` | 默认平滑器 | 平滑步骤失败即整段失败 |
| `goal_reached_tolerance` | 0.20 m（不生效） | 位置容差 | 真正生效的是 `checker_options.goal_checker.xy_goal_tolerance`（0.15） |
| `bt_loop_duration` | 10 ms（不生效） | 树 tick 周期 | 周期由 `BtDefaults` 按树写死：导航 10、跟踪 20、遥操 50 ms |
| `default_server_timeout` | 20000 ms（不生效） | action 超时 | `BtDefaults` 固定 20000 ms，改这里不变 |
| `local_survival_timeout` | 120 s（代码写死） | 局部存活时限 | 配置改了不生效，黑板固定写 120.0 |
| `plugin_lib_path` | 空 | 插件库目录 | 空表示用安装目录；改了要确认路径存在 |
| `enable_autolink_action_servers` | true（不生效） | 是否起 action 服务 | 两个 action server 始终创建，关掉也照起 |

`navigate_to_pose` 与 `navigate_through_poses` 两节虽然都有 `enable` 与 `behavior_tree_file`，但当前实现
不读它们：`task/common/navigator.cpp` 无条件创建两个 action server，树文件由 `BtDefaults` 按任务类型给出。
这份文件真正被读的只有 `global_frame`、`robot_base_frame`、`default_planner_id`、`default_controller_id`、
`default_smoother_id`、`plugin_lib_path` 与 `plugin_lib_names`；其余键失效的原因见
[失效配置](../20_Other/09_inert_settings.md)。

## 插件库清单

`plugin_lib_names` 有 **52 条**，每条是一个 CMake 目标名（去掉 `lib` 与 `.so`）：

```text
autonomy_behavior_tree_action_follow_path_action
autonomy_behavior_tree_condition_goal_reached_condition
autonomy_behavior_tree_decorator_rate_controller
```

命名规律是 `autonomy_behavior_tree_<类别>_<文件名词干>`，类别有 `action` / `condition` / `control` /
`decorator` 四种。清单里少一条，运行时症状是「节点类型不存在」而不是编译错误——XML 里的标签
在注册表里找不到。

## 行为树目录

| 目录 | 文件 |
|---|---|
| `navigation/` | `navigate_to_pose.xml`、`navigate_through_poses.xml`、`navigate_to_pose_exploration.xml`、`autonomy_tree_nodes.xml` |
| `charging/` | `dock.xml`、`undock.xml` |
| `mapping/` | `map_load.xml`、`map_ops.xml`、`map_set_pose.xml`、`map_clear_costmap.xml` |
| `localization/` | `localization.xml` |
| `teleop/` | `teleop.xml` |
| `tracking/` | `follow_person.xml`、`follow_target.xml` |

每个域一个目录，便于单独替换与对比。`autonomy_tree_nodes.xml` 是节点模型，不是可执行的树。

## 站点

`docks.yaml` 的最小结构：

```yaml
docks:
  default:
    type: "simple_charging_dock"
    frame: map
    pose: [0.0, 0.0, 0.0]
    id: "default"
```

`pose` 是 `[x, y, yaw]`，在 `frame` 指定的坐标系下。多桩就是多个键；`id` 用于按名指定。
桩位偏 10 cm，回充会在最后一段反复微调，看起来像「对不准」。

## 充电参数

`charging.pb.txt` 分两组：流程超时与控制器增益。

| 键 | 值 | 作用 |
|---|---|---|
| `controller_frequency` | 50.0 | 控制频率 |
| `initial_perception_timeout` | 5.0 | 初始感知等待 |
| `wait_charge_timeout` | 5.0 | 等待充电开始 |
| `dock_approach_timeout` | 30.0 | 整段对接时限 |
| `undock_linear_tolerance` / `undock_angular_tolerance` | 0.05 / 0.05 | 离桩完成判据 |
| `max_retries` | 3 | 重试次数 |
| `base_frame` / `fixed_frame` | `base_link` / `odom` | 坐标系 |
| `dock_backwards` | false | 是否倒车对接 |
| `dock_prestaging_tolerance` | 0.5 | 预备位容差 |

注意 `fixed_frame` 是 `odom` 而不是 `map`：对接阶段用连续里程计，避开地图跳变。

## 控制律

控制器是一段闭式律（`dock/smooth_control_law.hpp`）。设极坐标下 $r$ 为距离、$\varphi$ 为方位角、
$\delta$ 为航向误差：

$$
\text{prop}=k_\delta\bigl(\delta-\arctan(-k_\varphi\varphi)\bigr),\qquad
\text{fb}=\Bigl(1+\frac{k_\varphi}{1+(k_\varphi\varphi)^2}\Bigr)\sin\delta
$$

$$
\kappa=-\frac{\text{prop}+\text{fb}}{r},\qquad
v=\min\Bigl(\frac{v_{\max}}{1+\beta\lvert\kappa\rvert^{\lambda}},\ \frac{v_{\max}\,r}{r_{\text{slow}}},\ \sqrt{2ra_{\max}}\Bigr)
$$

$v$ 再钳到 $[v_{\min}, v_{\max}]$，然后 $\omega=\kappa v$，钳到 $\pm\omega_{\max}$；**若 $\omega$ 被钳住，
$v$ 会按 $v=\omega_{\max}/\lvert\kappa\rvert$ 反算**，使实际走出的圆弧与算出的曲率一致。

三个钳位各管一件事：$\beta\lvert\kappa\rvert^{\lambda}$ 让弯越急越慢，$r/r_{\text{slow}}$ 让最后一段减速，
$\sqrt{2ra_{\max}}$ 保证按最大减速度能在桩前停住。把 `deceleration_max` 调小会让第三项更早生效，
表现为「还没到就停」。

## 覆盖顺序

| 层 | 优先级（后者覆盖前者） |
|---|---|
| 代码缺省 | 最低 |
| `navigator.pb.txt` | 中 |
| `system/conf/*.pb.txt` 内嵌块 | 高 |
| XML 内联值 | 最高（仅限树内参数） |

同一个参数可能同时出现在四处。排查「改了不生效」时先确认加载的是哪一份——
`system/conf/autonomy.pb.txt` 里也有导航器配置块。

## 失效条件

| 条件 | 现象 |
|---|---|
| `behavior_tree_file` 写错或写绝对路径 | 无变化：当前实现不读，树名由常量给出 |
| `plugin_lib_names` 少一条 | 运行时「节点类型不存在」 |
| `default_planner_id` 拼错 | 规划请求失败，日志里是插件选不到 |
| 关闭 `enable_autolink_action_servers` | 无变化：两个 action server 始终创建 |
| 桩位偏 10 cm | 最后一段反复微调，看起来对不准 |
| `deceleration_max` 过小 | 提前停住，永远差最后一点 |

## 小结

任务配置分三层：`navigator.pb.txt` 管插件 id 与 52 条插件库；`behavior_tree/*.xml` 管流程，
按文件名相对 `task/conf/` 解析；`docks.yaml` 管站点。充电的五个增益进一条闭式律，三个钳位分别管
转弯减速、末段减速与停车距离。

## 延伸阅读

- 树结构与参数：[单点导航树](../16_Navigator/04_navigate_to_pose.md)
- 插件节点端口：[插件节点](../16_Navigator/05_bt_plugins.md)
- 执行互斥：[执行模式](06_execution_modes.md)

接下来读：[任务架构](05_architecture.md)。
