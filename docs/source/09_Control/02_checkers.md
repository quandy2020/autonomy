# 检查器

检查器回答两个问题：**到没到**、**卡没卡**。前者决定任务何时成功结束，后者决定何时放弃。
两者判错，都会让上层看到与事实不符的状态。实现位于 `autonomy/control/checker/`，一共 5 个类，
参数只有一个共享的 `CheckerOptions`。

## 问题与适用场景

一次导航任务的结束条件不是「路径走完了」，而是「位置、朝向、速度都到位了」。这三者构成
一个判定面，容差怎么定直接决定用户体验：太严会在终点反复微调，太松会停在离目标几十厘米
的位置。卡死判定同理，阈值与正常速度不匹配时会频繁误报。

| 场景 | 结论 | 理由 |
|---|---|---|
| 普通导航到点 | `SimpleGoalChecker` + `SimpleProgressChecker` | 中段只判位置，终止时位置与朝向都要满足 |
| 只要求位置、不要求朝向 | `PositionGoalChecker` | 两个入口都不判朝向，比 `SimpleGoalChecker` 更宽 |
| 需要确认停稳 | `StoppedGoalChecker` | 在 `SimpleGoalChecker` 的终止判据上再加线速度与角速度归零 |
| 窄道慢速通行 | 降 `required_movement_radius` | 换类不生效，只能调这一个参数 |
| 高速长距离 | 放宽进度阈值 | 否则每个控制周期都可能被判卡住 |

![5 个实现、2 个判据与 2 套缺省值](images/fig_checkers.png)

这张表的前四行要打个折扣：`autonomy/control/checker/` 下确实有 5 个实现，但
`ControllerServer::LoadPlugins()` 里只 `make_shared` 了两个——`SimpleGoalChecker` 与
`SimpleProgressChecker`，id 固定为 `goal_checker` 与 `progress_checker`。
`checker_options.goal_checker.plugin` 里的字符串会被读入，却没有参与选类；把配置改成
`PositionGoalChecker` 不会换掉实际使用的实现。

按场景换检查器目前只能改代码接上插件工厂；配置侧能调的只有两个 Simple 的参数。

## 数学原理

到点判定有两项判据，分别用在两个入口，不是一次性全部合取。中段入口（`IsGoalXYReached`）判的是
剩余路径长度与位置：

$$
L_{\text{rem}}\le\varepsilon_{L}\ \wedge\ \lVert p-p^{\text{goal}}\rVert\le\varepsilon_{xy}
$$

$\varepsilon_L$ 是 `path_length_tolerance`，用来处理「路径末端与目标点不重合」：规划器的容忍度可能
让路径在目标前 0.1 m 结束，只看位置就永远到不了。终止入口（`IsGoalReached`）判位置与朝向：

$$
\lVert p-p^{\text{goal}}\rVert\le\varepsilon_{xy}\ \wedge\ |\Delta\psi|\le\varepsilon_{\psi}
$$

哪些量参与由实现决定：`SimpleGoalChecker` 的两个入口就是上面两条；`PositionGoalChecker` 把朝向
那一项去掉，两个入口都不判 $\Delta\psi$；`StoppedGoalChecker` 在终止入口上再加速度两项。
把三者当成「同一公式的三个参数」是误读——换的是判据组合，不是阈值。

进度判定用滑动窗口内的位移：

$$
\max_{t-T\le\tau\le t}\lVert p(\tau)-p(t)\rVert\ge r
$$

$T$ 是 `movement_time_allowance`（默认 20 秒），$r$ 是 `required_movement_radius`（默认
0.10 m）。含义是「最近 20 秒内至少移动过 10 厘米」，否则判卡住。两者必须与正常速度匹配：
以 0.1 m/s 爬行时，20 秒也能走 2 米；但若速度为 0.005 m/s，就会被误判。

:::{note}
**两套缺省值要分清。** 20 秒与 0.10 米来自 `conf/controller.pb.txt`（实际生效值）；代码里的兜底
是 10 秒与 0.5 米，只在 `checker_options` 整段缺失时才用。删掉配置块会让容差突然变宽，表现为
「卡住不报、到点不准」。
:::

`stateful` 打开后，目标判定会记住「已经满足过」，避免机器人被推离后再次判为未到达。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
stateDiagram-v2
  state "执行中" as Executing
  state "已到达" as GoalReached
  state "卡住" as Stuck
  state "已取消" as Canceled
  [*] --> Executing
  Executing --> GoalReached: 位置/朝向/路径末端都满足
  Executing --> Stuck: 窗口内位移不足
  Executing --> Canceled: 上层取消
  GoalReached --> [*]
  Stuck --> [*]
  Canceled --> [*]
  classDef running fill:#eff6ff,stroke:#2563eb,color:#1e293b
  classDef ok fill:#ecfdf5,stroke:#059669,color:#1e293b
  classDef blocked fill:#fff7ed,stroke:#d97706,color:#1e293b
  classDef canceled fill:#fef2f2,stroke:#dc2626,color:#1e293b
  class Executing running
  class GoalReached ok
  class Stuck blocked
  class Canceled canceled
```

## 数据流与接口

检查器不是独立进程，它在 `FollowPath` action 的执行循环里被调用，每个控制周期一次。

| 输入 | 来源 | 说明 |
|---|---|---|
| 当前位姿 | 定位 / TF | 判断位移与朝向 |
| 目标位姿 | `FollowPath.Goal` 或路径末端 | 判断到点 |
| 当前速度 | 控制器输出或里程计 | `StoppedGoalChecker` 使用 |

| 输出 | 消费方 | 说明 |
|---|---|---|
| `SUCCEEDED` | 行为树 / 任务层 | 任务完成 |
| `ABORTED` | 行为树 / 任务层 | 卡死或被取消 |
| `distance_to_goal` | 反馈通道 | 上层显示进度 |

请求里的 `goal_checker_id` 与 `progress_checker_id` 会在已注册的检查器里查一次，查不到就回落到默认组合。
由于 `LoadPlugins()` 只注册了 `goal_checker` 与 `progress_checker` 两个 id，写别的值不会报错、也不会
换成别的实现，只会静静回落——这是「配了 id 没反应」的直接原因。

## 参数

参数定义在 `control/proto/checker_options.proto`，默认值取自 `control/conf/controller.pb.txt`
的 `checker_options` 段。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `goal_checker.xy_goal_tolerance` | double，0.1 | 位置容差，米 | 过小时终点前反复微调；过大时停得离目标远 |
| `goal_checker.yaw_goal_tolerance` | double，0.2 | 朝向容差，弧度（约 11°） | 过小在大转弯半径的底盘上反复修正 |
| `goal_checker.path_length_tolerance` | double，0.35 | 路径末端与目标的允许间距 | 小于规划器 `tolerance` 时永远判不到点 |
| `goal_checker.stateful` | bool，true | 是否记住已达成 | 关闭后机器人被推离会重新判为未到达 |
| `goal_checker.plugin` | string，不参与选类 | 检查器类名的声明位 | 填什么都用默认实现 |
| `progress_checker.required_movement_radius` | double，0.10 | 窗口内最小位移，米 | 过大会把慢速正常行进判为卡住 |
| `progress_checker.movement_time_allowance` | double，20 | 窗口长度，秒 | 过短在窄道里频繁误报 |

三个容差之间存在约束：`path_length_tolerance` 必须大于规划器的 `tolerance`（NavFn 默认 0.1），
否则路径永远停在目标之外。这是「到点失败」最常见的原因。

## 使用指南

检查器随控制器一起加载，切换检查器只改请求字段：

```bash
autolink action send_goal /follow_path \\
  '{"controller_id": "graceful_controller", "goal_checker_id": "SimpleGoalChecker", "progress_checker_id": "SimpleProgressChecker"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

排查「到点失败」时按这个顺序看：

```text
1. 路径末端离目标多远（与 path_length_tolerance 比）
2. 规划器 tolerance 是多少（NavFn 默认 0.1）
3. 朝向误差是否超过 yaw_goal_tolerance
4. 是否被进度检查器先判为卡住
```

第 4 条容易被忽略：卡死判定优先于到点判定，若两者同时触发，上报的是 `ABORTED` 而不是
`SUCCEEDED`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 到点后仍继续微调 | `xy_goal_tolerance` 过小 | 提到 0.15 |
| 停在目标前 0.2 m 就报成功 | `xy_goal_tolerance` 过大 | 降到 0.05 |
| 永远不到点 | `path_length_tolerance` 小于规划器 `tolerance` | 提高到 0.4 |
| 慢速行进被判卡住 | `required_movement_radius` 过大 | 降到 0.05 |
| 原地转向被判卡住 | 0.35 rad 门限写死，转不够 | 提高转速，或改 `yaw_progress_rad_` 重编 |
| 被推离后重新判未到达 | `stateful` 关闭 | 打开它 |

## 小结

检查器把「到没到」写成三个容差的合取，把「卡没卡」写成滑动窗口位移。调参的关键是让容差与
规划器的容忍度、底盘的最小转弯半径、正常行驶速度三者的量级一致。

## 延伸阅读

- 控制器如何使用检查器：[控制架构](01_architecture.md)
- 速度限幅：[速度平滑器](03_velocity_smoother.md)
- 规划器容忍度：[NavFn 规划器](../08_Planning/03_navfn.md)
