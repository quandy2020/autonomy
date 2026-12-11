# 行为树算法

行为树不是求解器，而是一组带状态的调度原语：它决定「先做什么、失败了怎么办、什么时候重来」。
本页把四种控制节点的语义写成状态转移，并给出本仓库三个自定义节点的真实行为——
`PipelineSequence`、`RecoveryNode`、`RoundRobin`，以及 `RateController` 的节流不变式。

## 问题与适用场景

导航流程是「检查前置条件 → 规划 → 跟随」的串行链，但跟随进行中路径需要周期性刷新，失败后
还要退出来清代价地图、后退、原地转。这些需求用状态机写要维护十几个状态与转移，用行为树只需
两三个组合节点。行为树的代价是每拍都要重估树，因此节点的 tick 必须足够便宜。

| 场景 | 结论 | 理由 |
|---|---|---|
| 导航、巡检、回充等流程编排 | 首选 | 流程与算法解耦，改流程只改 XML |
| 需要持续重估条件的流程 | 适合 | `ReactiveFallback` 每拍重估，条件一变立刻切换 |
| 硬实时控制回路 | 不适合 | 树每拍重估，不适合微秒级路径 |
| 一次性批处理 | 用服务 | 没有中间状态可编排 |

## 数学原理

设节点集合 $N$，每个节点在某一拍返回 $\sigma\in\{\text{SUCCESS},\text{FAILURE},\text{RUNNING}\}$。
组合节点的语义就是这三个值上的代数运算。

序列（Sequence）是逻辑与，任一失败即失败；选择（Selector）是逻辑或，任一成功即成功：

$$
\sigma_{\text{seq}}=\bigwedge_{i}\sigma_i,\qquad
\sigma_{\text{sel}}=\bigvee_{i}\sigma_i
$$

两者都对 $\text{RUNNING}$ 有特殊处理：遇到 $\text{RUNNING}$ 立即返回，下次 tick 从该子节点继续，
这就是「记忆」的来源。

响应式（Reactive）系列取消这份记忆：每拍从头重估，条件一旦变化立刻改走另一支。

$$
\sigma_{\text{reactive}}=\begin{cases}
\sigma_0 & \text{若 } \sigma_0\ne\text{FAILURE}\\
\sigma_1 & \text{否则}
\end{cases}\qquad\text{（每拍重算，不保留进度）}
$$

这就是 `navigate_to_pose.xml` 把 `GoalReached` 放在 `ReactiveFallback` 左支的原因：目标到达
是一个瞬时条件，必须每拍检查，否则跟随永远在跑、永远不到点。

本仓库第一个自定义节点是 `PipelineSequence`。普通序列在子节点 $\text{RUNNING}$ 时只 tick 那一个
子节点，导致后面的 `FollowPath` 一跑起来，前面的 `RateController` 就不再被 tick，重规划停止。
`PipelineSequence` 改成「每拍重 tick 前缀 $[0..k]$」：

$$
\text{tick}_t=\bigl(\text{child}_0,\ \text{child}_1,\ \ldots,\ \text{child}_k\bigr),\qquad
k=\text{当前最深已激活下标}
$$

![并行重规划与失败重试](images/fig_bt_control.png)

左图是这份语义的时序：`FollowPath` 一直是 `RUNNING`，而 `ComputePathToPose` 每 4 秒被重新
执行一次——因为 `RateController` 也被每拍重 tick，到点才放行一次子节点。

第二个自定义节点是 `RecoveryNode`，它只有两个子节点：主子树与恢复子树。设重试上限为 $R$
（`number_of_retries`），其状态转移为：

$$
\sigma=\begin{cases}
\sigma_0 & \text{主子树返回 SUCCESS / RUNNING}\\
\text{tick}(\text{child}_1) & \sigma_0=\text{FAILURE}\ \wedge\ r<R\\
\text{FAILURE} & \sigma_0=\text{FAILURE}\ \wedge\ r\ge R
\end{cases}
$$

恢复子树每成功一次，$r\leftarrow r+1$，随后重新从主子树开始。要点有三：恢复子树**失败**会直接
让整棵树上抛 `FAILURE`，不会再把 $r$ 用完；$r$ 在 `halt()` 时归零；主子树成功时会把恢复子树
一并 `halt`。右图是 $R=3$ 的时序：两次失败各触发一轮恢复，第三次成功。

第三个自定义节点是 `RoundRobin`。恢复动作不能总用同一个——后退一次有用，连续后退三次只会
越退越远。轮转的语义是「从上次失败的下一个孩子继续」：

$$
\text{next}=(\text{last}+1)\bmod |N|,\qquad \text{成功即整体成功，全部失败才失败}
$$

`navigate_to_pose.xml` 的恢复子树正是三个动作轮转：后退 0.55 m、清全局代价地图、原地转 0.6 rad。

最后是 `RateController` 的节流不变式。它限制的不是「多久 tick 一次」，而是「多久**完成一次**」：

$$
\text{tick}_{t}(\text{child})=\begin{cases}
\text{child 上一拍为 RUNNING} & \text{无条件放行}\\
\text{SUCCESS} & t-t_{\text{last}}<1/f\\
\text{tick(child)},\ t_{\text{last}}\leftarrow t & \text{否则}
\end{cases}
$$

第一条是必须的：0.25 Hz 配合 3 秒的 action 超时，若在 `ComputePathToPose` 处于 `RUNNING` 时
也按频率跳过 tick，规划结果还没被轮询就已经超时。源码注释里专门写了这一点。

## 数据流与接口

节点之间不直接调用，全部经黑板（blackboard）传值。端口名在 XML 里以 `{}` 引用：

| 端口 | 方向 | 类型 | 谁写 | 谁读 |
|---|---|---|---|---|
| `goal` | 黑板 | `PoseStamped` | 任务层 | `GoalReached`、`ComputePathToPose` |
| `path` | 黑板 | `nav_msgs/Path` | `ComputePathToPose`、`SmoothPath` | `FollowPath` |
| `path_revision` | 黑板 | int | `ComputePathToPose` | `FollowPath`（判断路径是否换过） |
| `goal_epoch` | 黑板 | int | 任务层 | `RateController`（换目标时作废旧路径） |
| `selected_planner` / `selected_controller` / `selected_smoother` | 黑板 | string | 三个 `*Selector` | 对应的 action 节点 |
| `compute_path_error_code` / `follow_path_error_code` | 黑板 | int | action 节点 | 状态上报 |

`path_revision` 与 `goal_epoch` 是本仓库相对通用行为树额外加的两个字段，解决同一类问题：
**黑板上的值是旧的**。前者让 `FollowPath` 知道路径被替换过、要重新对齐起点；后者让
`RateController` 在目标变化时丢掉上一次的 `SUCCESS`，否则会继续沿旧端点跟随。

## 参数

### 节点端口

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `RecoveryNode.number_of_retries` | int，1（树里写 3） | 最多恢复几轮 | 过大时反复后退、原地转，任务迟迟不失败；过小则一次瞬时失败就放弃 |
| `RoundRobin.wrap_around` | bool，true | 失败后是否回到第一个 | 关闭后一轮用完即失败，恢复动作只用得上第一个 |
| `RateController.hz` | double，1.0（树里写 0.25） | 子节点完成一次后的最小间隔 | 过大则规划频繁重算、吃满 CPU；过小则路径跟不上环境变化 |
| `GoalReached.goal_reached_tol` | double，`navigation.cpp` 常量注入，0.10 | 位置容差，米 | 过大提前判到达；过小时目标被膨胀覆盖就永远到不了 |
| `GoalReached.goal_reached_yaw_tol` | double，树里写 3.15 | 朝向容差，弧度 | 3.15 约等于 π，等于不判朝向——因为规划器没开末端朝向 |
| `GoalReached.transform_tolerance` | double，1.0 | 查 TF 的容忍时间，秒 | 过小在 TF 抖动时判失败 |
| `ComputePathToPose.path_revision` | int | 输出路径版本号 | 不连时 `FollowPath` 无法感知换路 |
| `SmoothPath.max_smoothing_duration` | double，1.0 | 平滑时间上限，秒 | 过小时平滑被截断，末段仍有尖角 |
| `BackUp.backup_dist` | double，0.55 | 后退距离，米 | 与恢复半径不匹配时会退进墙里 |
| `BackUp.backup_speed` | double，0.20 | 后退速度，m/s | 过快时后向感知来不及 |
| `BackUp.time_allowance` | double，5.0 | 超时，秒 | 过小则后退没做完就被判失败 |
| `Spin.spin_dist` | double，0.6 | 旋转角度，弧度 | 过大浪费节拍；过小扫不到新视野 |

### 调度参数

调度参数来自 `BtDefaults` 与 task 选项；`task/conf/navigator.pb.txt` 里的同名字段当前不读：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `bt_loop_duration` | int，导航树 10（`BtDefaults`） | 树 tick 周期，毫秒 | 改 `navigator.pb.txt` 无效；要改得动 `bt_defaults.cpp` |
| `default_server_timeout` | int，20000（固定） | 单个 action 的超时，毫秒 | `BtDefaults` 写死，配置改不动 |
| `local_survival_timeout` | int，120（黑板常量） | 任务本地存活时间，秒 | `navigator.pb.txt` 不读，改常量才生效 |
| `goal_reached_tolerance` | double，0.10（常量） | 注入 `GoalReached` 的默认容差 | `navigator.pb.txt` 的 0.20 不生效 |

## 使用指南

改流程不需要改代码，改 `<root>` 下的树即可。下面这段就是仓库里 `navigate_to_pose.xml` 的骨架：

```xml
<RecoveryNode name="SafeNavigate" number_of_retries="3">
  <ReactiveFallback name="NavigateOrArrive">
    <GoalReached goal="{goal}" goal_reached_tol="{goal_reached_tol}"
                 goal_reached_yaw_tol="3.15" transform_tolerance="1.0"/>
    <Sequence name="GlobalMode">
      <InitialPoseReceived/>
      <TransformAvailable child="{robot_base_frame}" parent="{global_frame}"/>
      <PipelineSequence name="GlobalNavigatePipeline">
        <RateController hz="0.25">
          <Sequence name="PlanAndSmooth">
            <ComputePathToPose goal="{goal}" path="{path}"/>
            <SmoothPath unsmoothed_path="{path}" smoothed_path="{path}"/>
          </Sequence>
        </RateController>
        <FollowPath path="{path}"/>
      </PipelineSequence>
    </Sequence>
  </ReactiveFallback>
  <RoundRobin name="NavigationRecovery">
    <BackUp backup_dist="0.55" backup_speed="0.20" time_allowance="5.0"/>
    <ClearEntireCostmap service_name="/global_costmap/clear_entirely_global_costmap"/>
    <Spin spin_dist="0.6" time_allowance="3.0"/>
  </RoundRobin>
</RecoveryNode>
```

三层结构一眼能读出来：外层负责失败重试，中层负责「到点了没有」的每拍判断，内层负责
「一边跟随一边重规划」。

新增一个动作节点分三步：在 `navigation/plugins/action/` 写类、用 `BT_REGISTER_NODES` 注册
类型名、把生成的库名加进 `navigator.pb.txt` 的 `plugin_lib_names`。库名约定是
`autonomy_behavior_tree_action_<节点 snake_case>`，与 CMake 目标名一致。

调试时先看状态日志：`bt_status_logger` 会记录每个节点的状态迁移，卡在某个节点上说明它的
前置条件没满足。比在界面上猜快得多。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 到了目标点仍不停 | `GoalReached` 不在 `ReactiveFallback` 左支，或容差过小 | 检查树结构与 `goal_reached_tol` |
| 跟随在跑但路径不更新 | 用了普通 `Sequence` 而非 `PipelineSequence` | 换控制节点 |
| 规划频繁超时 | `RateController` 在 `RUNNING` 时跳过了 tick | 确认用的是本仓库的实现 |
| 换目标后仍走旧路径 | `goal_epoch` 未注入或 `path_revision` 未连 | 检查黑板键 |
| 恢复动作反复后退 | 用 `Sequence` 做恢复而非 `RoundRobin` | 换轮转节点 |
| 恢复一次就整体失败 | 恢复子树自身返回 `FAILURE` | 恢复节点应当「尽力而为」，内部用 `ForceSuccess` 包裹 |
| 树 tick 占用过高 | 周期由 `BtDefaults` 固定，节点 tick 太重 | 改 `bt_defaults.cpp` 的周期，或把重活移进 action |

## 小结

四种组合节点加上三个自定义节点构成了全部调度能力。关键在于分清「记忆」与「重估」：
`Sequence` 记住进度，`ReactiveFallback` 每拍重估；`PipelineSequence` 让前缀持续被 tick，
`RecoveryNode` 用 $R$ 次重试把瞬时失败吸收掉，`RoundRobin` 保证恢复动作轮换。

## 延伸阅读

- 树的运行循环与黑板：[行为树引擎](03_bt_engine.md)
- 完整树实例与端口注入：[单点导航树](04_navigate_to_pose.md)
- 节点清单与实现：[插件节点](05_bt_plugins.md)
- 规划与控制如何被调用：[规划算法总览](../08_Planning/02_planner_algorithms.md)
