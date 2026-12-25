# 跟随

跟随是**两段**：感知侧算目标与路径，任务侧按版本把路径交给控制器。本页把两段都写清楚，因为它
最容易被误当成一个「感知组件」或一环「地形网格」。

![感知发话题、闸门判新鲜、任务按版本执行](images/fig_follow_chain.png)

左边两个框是产出方，中间是 500 ms 的新鲜度闸门，右边是消费方。看这张图记住两点：**目标与路径
同生共死**，以及**同版本不重发**。

## 数据流与接口

输入是跟踪器的目标列表与地图位姿，输出是三个通道；三者必须同帧同版本。

| 话题 | 内容 | 类型 |
|---|---|---|
| `/perception/follow/select` | 当前选中的目标编号 | 选择结果 |
| `/perception/follow/target` | 目标在地图坐标系下的位姿 | `PoseStamped` |
| `/perception/follow/path` | 跟随路径 | `nav_msgs/Path` |

三个名字写死在 `TrackingClient` 的常量里（`kFollowSelectTopic` / `kFollowTargetTopic` /
`kFollowPathTopic`），改名字要同时改产出方与消费方。

## 闸门：500 ms

`kFollowDataTimeout = 500 ms`。消费方对 `target` 与 `path` 各自记录接收时刻，判定很简单：

$$
\text{fresh}(t)=\bigl[\,0 \le t_{\text{now}}-t_{\text{recv}} \le 500\ \mathrm{ms}\,\bigr]
$$

任一不满足，或者 `path.poses` 为空，**两者一起清空**：

```cpp
if (!has_shadow_target_ || !has_shadow_path_ || shadow_path_.poses().empty() ||
    !is_fresh(shadow_target_receive_time_) || !is_fresh(shadow_path_receive_time_)) {
    target->Clear();
    path->Clear();
    *distance = 0.0F;
```

这条「一起清空」是关键设计：路径不会脱离目标单独存活。否则目标消失后机器人会继续沿旧路径走到
一个空的终点。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| 新鲜度窗口 | 500 ms，编译期常量 `kFollowDataTimeout` | 判定目标与路径是否过期 | 改动需重编；只看一个通道会误判 |
| `revision` | 随路径下发的版本号 | 决定是否重发跟随 | 每拍自增会反复重置控制器 |
| 目标选择 | 指定编号或空 | 空时取像素面积最大的候选 | 人群里会跳到更「大」的人 |
| `path.poses` | 非空 | 空路径与过期同效 | 空路径时目标也一起被清空 |

前两项没有配置项：窗口是常量，`revision` 由产出方维护。把它们当运行期可调参数，是这一页最常见的误解。

## 执行：按 revision

任务侧在 `autonomy/task/tracking/`，用三个节点：

| 节点 | 类型 | 作用 |
|---|---|---|
| `ComputeFollowGoal` | 同步动作 | 由跟踪器算出一个 `goal` 写进黑板 |
| `TargetLocked` | 条件 | 目标是否锁定 |
| `FollowShadowPath` | 异步动作 | 把 `path` 交给 `FollowPath` 执行 |

`FollowShadowPath` 的判据按顺序是：

| 情况 | 返回 | 原因 |
|---|---|---|
| 取不到路径或为空 | `FAILURE` | 先判可用性 |
| `FollowPath` 服务未就绪 | `FAILURE` | 服务不在，发也没用 |
| `revision` 变了 | `RUNNING` | 重新开始一次跟随 |
| `revision` 未变且已完成 | `RUNNING` | 保持，不重复下发 |

最后一行是重点：**同一个版本不重复发**。每拍重发同一个目标会把控制器的状态反复清零，表现为
走走停停。这就是「shadow path」的含义——路径有一份版本号，节点只对它没见过的版本动手。

## 与 RPC 的关系

对外是 `FollowService` 的服务端流（`Follow` + `Pause` / `Resume` / `Cancel` / `GetStatus`），
`FollowState` 有八个值（`IDLE`、`ACQUIRING`、`FOLLOWING`、`LOST_TARGET`、`FAILED`、
`CANCELLED`、`PAUSED` 等）。

:::{warning}
**先分清看的是哪一层。** RPC 的 `FollowState` 与上面 BT 节点的返回值是两套东西：`LOST_TARGET` 时流不关闭（等重新捕获），
而 BT 侧对应的往往是 `TargetLocked` 返回失败——排查时要分清看的是哪一层。
:::

## 目标选择

| 方式 | 行为 | 风险 |
|---|---|---|
| 指定编号 | 跟指定目标 | 依赖跟踪器维持身份 |
| 不指定 | 取视野内最大的行人框 | 人群里会跳变 |

「最大的框」是像素面积最大的候选，不是距离最近的。近距离侧身的人可能面积小，被远处正面的人
盖过——这是默认策略最典型的误选。

## 使用指南

按「产出、闸门、执行」三段验证，每段一条命令：

```bash
autolink channel hz /perception/follow/target     # 产出：目标在更新
autolink channel hz /perception/follow/path       # 产出：路径在更新
autolink channel echo /perception/follow/select   # 选中了谁
```

再查执行侧：导航任务是否在跑、目标是否锁定。三段都对仍不走，问题在控制器或底盘，不在跟随感知。

要区分「目标丢失」与「路径过期」，看两条通道的接收时刻：只有一个停更属于产出侧问题，两个同时停更
才会触发「一起清空」。

## 失败模式

| 现象 | 先查 | 判据 |
|---|---|---|
| 完全不动 | `/perception/follow/path` 有没有频率 | 没有就是产出侧没跑 |
| 走两步就停 | 是否每拍都 `revision` 在变 | 变则控制器被反复重置 |
| 目标消失后仍前进 | 500 ms 闸门是否生效 | 过期应清空，不清空就是 bug |
| 人群中认错人 | 是否指定了编号 | 默认策略按面积选 |
| 跟随滞后 | `target` 的位姿来源 | 用采集时刻而非处理时刻 |

## 失效条件

| 条件 | 后果 |
|---|---|
| 只发 `path` 不发 `target` | 闸门判过期，两者一起清空 |
| `revision` 每拍自增 | 控制器不断重启，走走停停 |
| 用处理时刻做位姿查询 | 目标滞后于实际位置 |
| 把 BT 返回值当 RPC 状态 | 两层语义不同，判断错误 |

## 小结

跟随由感知侧产三个话题、任务侧按版本执行。500 ms 闸门让目标与路径同生共死，`revision` 决定
重发还是等待。RPC 的 `FollowState` 与 BT 返回值是两层状态，不要混用。

## 延伸阅读

- 基础任务与检测：[视觉检测](07_vision_detection.md)
- 控制器如何消费路径：[控制器总览](../09_Control/04_controller_algorithms.md)
- 跟随命令接口： [跟随命令](../15_Bridge/rpcs/08_follow_command.md)

接下来读：[探索的感知侧](12_exploration.md)。
