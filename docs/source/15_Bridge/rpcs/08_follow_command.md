# 跟随命令

跟随服务（`FollowService`）让机器人跟着一个动态目标走。它与导航共享控制面，但目标来源不同——
不是地图坐标，而是感知给出的目标标识；结束条件也不同——不是「到达」，而是「目标丢失」或
主动取消。

## 问题与适用场景

跟随的难点不在控制，而在目标会丢。人在走廊拐角消失三秒再出现，如果按「丢了就失败」处理，跟随
永远跑不长；如果按「丢了就当还在原地」处理，车会撞上去。接口因此把 `LOST_TARGET` 设计成一个
**非终止状态**：流保持打开，等目标重新捕获。

| 场景 | 结论 | 理由 |
|---|---|---|
| 人员跟随 | 首选，`target_type = PERSON` | 感知侧有稳定的人体跟踪 |
| 跟随一台设备 | `OBJECT` / `VEHICLE` | 类型影响感知选用的检测头 |
| 短时遮挡 | 继续跑，等 `LOST_TARGET` 自愈 | 不关流是关键 |
| 长时间丢失 | 靠上层超时取消 | 接口自己不设「丢多久算失败」 |
| 保持固定距离 | 用 `desired_distance_m` | 这是唯一的控制参数 |

## 七个状态

| 状态 | 值 | 是否持有目标 |
|---|---|---|
| `FOLLOW_STATE_IDLE` | 1 | 否 |
| `FOLLOW_STATE_ACQUIRING` | 2 | 是 |
| `FOLLOW_STATE_FOLLOWING` | 3 | 是 |
| `FOLLOW_STATE_LOST_TARGET` | 4 | **是** |
| `FOLLOW_STATE_FAILED` | 5 | 否 |
| `FOLLOW_STATE_CANCELLED` | 6 | 否 |
| `FOLLOW_STATE_PAUSED` | 7 | 是 |

第四行是这份定义里最关键的一条。proto 注释写的是「LOST_TARGET keeps the stream open for
reacquisition」，也就是**丢目标不关流**。流只在四种情况下关闭：

$$
\text{close}\iff \text{Cancel}\vee\text{FAILED}\vee\text{normal\_end}\vee\text{disconnect}
$$

注意这里比导航多了一个 `normal_end`：跟随没有「终点」，所以正常结束只可能由上层取消或业务
判定完成触发。

`active` 字段的语义正好对应四个「仍在跟」的状态：

$$
\text{active}=\text{state}\in\{\text{ACQUIRING},\ \text{FOLLOWING},\ \text{LOST_TARGET},\ \text{PAUSED}\}
$$

proto 注释把这条写成了明文。客户端判「会话是否还活着」看 `active`，判「跟得好不好」看 `state`。

![跟随会话时间线与客户端两种做法](../images/fig_follow_timeline.png)

左图是一次真实会话：两次遮挡都落在 `LOST_TARGET`，流与槽位都没有释放，重获捕后直接回到 `FOLLOWING`。右图是两种客户端写法的差别：一丢就断开重连会撞上 `FOLLOW_BUSY`，而保持流、累计丢失时间才能把会话跑完。


## 目标来源

`FollowRequest` 有六个字段，前四个决定「跟谁」：

| 字段 | 类型 | 留空的后果 |
|---|---|---|
| `target_type` | `FollowTargetType` | 默认 `UNKNOWN`，由实现决定 |
| `target_id` | string | 留空表示「由实现选一个」，例如最近的人 |
| `hint_pose` | `Pose` | 留空表示不给初始位置提示 |
| `goal_id` | string | 留空则生命周期方法只能操作「当前」 |

`target_type` 的四个取值不只是标签，它会决定感知侧用哪个检测头：`PERSON` 走人体检测与跟踪，
`OBJECT` / `VEHICLE` 走通用检测。传错类型不会报错，只会跟错东西。

`target_id` 留空是「实现自选」而不是「随便跟」。多目标场景必须显式给 id，否则两次调用可能跟到
不同的人。

## 唯一的控制参数

`FollowOptions` 只有一个字段：

| 字段 | 类型 | 默认 | 含义 |
|---|---|---|---|
| `desired_distance_m` | optional float | 实现默认 | 期望的跟随距离，米 |

它是 `optional`，注释写「Unset/0 = implementation default」。用 `optional` 的原因很实际：如果
用普通 float，传 0 会被当成「距离目标 0 米」，车会贴上去；用 `optional` 才能区分「我要 0 米」与
「我没意见」。

距离外的一切（速度上限、避障策略、丢失后的搜索轨迹）都不在这个接口里，它们来自任务侧配置与
控制器的本地避障。这也是跟随接口比导航简单的原因：它不承诺路径，只承诺「跟着」。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[Follow 请求] --> B[TaskMuxer TryAcquire FOLLOW]
  B -->|busy| Z[FOLLOW_BUSY 902]
  B -->|ok| C[跟随任务]
  C --> D{目标可见?}
  D -->|是| E[FOLLOWING 帧]
  D -->|否| F[LOST_TARGET 帧，流保持]
  F --> D
  E --> G[Cancel]
  G --> H[终态，关流]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,Z,C,G process
  class E,F,H data
  class D decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 方法 | 模式 | 说明 |
|---|---|---|
| `Follow` | 服务端流 | 会话主入口 |
| `Pause` / `Resume` | 一元 | `PAUSED` 不关流 |
| `Cancel` | 一元 | 释放槽位 |
| `GetStatus` | 一元 | 返回 `FollowResponse`，与流帧同类型 |

忙碌码是 `FOLLOW_BUSY`（902），与导航的 105、遥控的 1200 分属不同码段。客户端按域判断，不要
写死一个数值。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `desired_distance_m` | optional float，`FollowOptions`，未设置取实现默认 | 期望跟随距离 | 过小时贴近目标，过大时容易丢 |
| `target_type` | 枚举 `FollowTargetType`，`FollowRequest`，缺省 `UNKNOWN` | 选检测头 | 传错时跟错对象 |
| `target_id` | string，`FollowRequest`，空 | 指定目标 | 多目标时跟到别人 |
| 丢失超时 | 接口不设，由上层策略给 | 丢多久后放弃 | 不设时可能一直处于 `LOST_TARGET` |

最后一行是这套接口的一个刻意留白：它不定义「丢多久算失败」，因为不同场景差别太大（室内人员跟随
容忍几秒，厂区车辆跟随可能只容忍几百毫秒）。上层必须自己判。

## 使用指南

```bash
grpcurl -plaintext -d '{"target_type": "FOLLOW_TARGET_TYPE_PERSON",
  "options": {"desired_distance_m": 1.2}}' \
  localhost:5005 automsgs.rpcs.follow.FollowService/Follow
```

客户端的处理逻辑应当把「丢失」当常态：

```text
1. 读帧，switch(state)
2. LOST_TARGET：不要退出，记一次丢失时间
3. 丢失累计超阈值 → Cancel（由上层决定阈值）
4. FAILED / CANCELLED → 结束，不再重连
```

第 2 步是最容易写错的地方：很多客户端看到「目标丢失」就断开重连，结果是每次遮挡都重开一个
会话，而旧会话可能还占着槽位，新请求会拿到 `FOLLOW_BUSY`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `FOLLOW_BUSY`（902） | 上一个跟随会话未取消 | 先 `Cancel` |
| 断流后重连被拒 | 旧会话仍持有槽位 | 先取消再重连 |
| 一直停在 `ACQUIRING` | 视野里没有符合类型的目标 | 给 `hint_pose` 或换 `target_type` |
| 频繁 `LOST_TARGET` | `desired_distance_m` 过大 | 拉近到 1.0–1.5 m |
| 跟错对象 | `target_id` 留空 | 显式指定 |
| 车贴到人身上 | 距离传了 0 且被当作有效值 | 留空用默认，或给正常值 |

## 小结

跟随的关键设计是 `LOST_TARGET` 不关流、不释放槽位，把「短时遮挡」这种常态交给状态自愈，把
「丢多久算失败」交给上层。控制参数只有一个 `desired_distance_m`，且是 `optional`——避免 0 被
误当成有效距离。客户端最容易犯的错是「一丢就重连」。

## 延伸阅读

- 流与关流规则：[流式接口](05_stream_api.md)
- 状态码分段：[公共类型](03_common_types.md)
- 目标检测如何被复用：[视觉检测](../../10_Perception/07_vision_detection.md)
