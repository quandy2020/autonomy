# 地图命令

`MapService` 有 10 个 RPC，分两组：四个管**建图会话**，六个管**地图仓库**。两组共享同一套标识
规则，但状态与错误码完全不同——把建图当成「存一张图」，是这一章最常见的误解。

![MapService 的调用链、两份状态与三个容易踩空的地方](../images/fig_map_command.png)

看这张图先分清上下两层：上面是请求走过的五个环节，下面左边是桥自己记的 `session_state_`，右边是
下游任务真实汇报的状态。两者不自动同步，这是本页大多数排障结论的来源。

## 问题与适用场景

建图是一个有过程的会话：开始、跑若干分钟、结束、落盘。地图仓库则是增删改查：列表、取图、读
元数据、保存、删除、设为当前。混在一起会让接口既不像会话也不像 CRUD，因此这里显式分成两组。

| 需求 | 方法组 | 说明 |
|---|---|---|
| 现场建一张新图 | 会话组 `StartMapping → FinishMapping` | 有中间状态 |
| 只看建到哪了 | `GetMappingStatus` | 一元快照 |
| 列出已有地图 | 仓库组 `ListMaps` | 元数据清单，不含栅格 |
| 取某张图的栅格 | `GetMap` | 可回退到实时缓冲 |
| 切换作业地图 | `SetCurrentMap` | 影响定位与规划 |
| 删一张旧图 | `DeleteMap` | 只按标识删 |

## 会话组

四个方法对应建图的完整生命周期：

| 方法 | 前置 | 失败表现 |
|---|---|---|
| `StartMapping` | 当前不处于 `MAPPING` | 已建图中 → `MAPPING_BUSY`（1100），消息 `mapping already active` |
| `FinishMapping` | 当前处于 `MAPPING` | 未在建图 → `INVALID_ARGUMENT`（2），消息 `no active mapping` |
| `CancelMapping` | 无 | 取消后状态回 `IDLE` |
| `GetMappingStatus` | 无 | 返回 `MappingStatus` 快照 |

这里有一处**不对称**，值得单独记住：重复开始用的是域码 `MAPPING_BUSY`（1100），而「没在建图时
结束」用的是通用码 `INVALID_ARGUMENT`（2）。客户端如果只按 1100 判断「建图相关失败」，会漏掉
第二种。

$$
\text{start}\ \text{失败}\Rightarrow1100,\qquad
\text{finish}\ \text{失败}\Rightarrow2
$$

五个会话状态：

| 状态 | 值 | 说明 |
|---|---|---|
| `MAPPING_STATE_IDLE` | 1 | 无会话；任务成功也映射到它 |
| `MAPPING_STATE_MAPPING` | 2 | 正在建图；任务一切非终态都映射到它 |
| `MAPPING_STATE_SAVING` | 3 | 枚举里有，当前实现从不赋值 |
| `MAPPING_STATE_FAILED` | 4 | 建图任务失败 |
| `MAPPING_STATE_CANCELLED` | 5 | 枚举里有，当前实现从不赋值 |

五个值里只有三个会被真正用上。`MappingStub` 的 `ToMappingState` 把任务状态压成三档：成功 →
`IDLE`，失败 → `FAILED`，其余一律 → `MAPPING`。所以 `SAVING` 与 `CANCELLED` 是留给未来的定义，
当前不会出现在任何响应里——按这两个值写分支的客户端永远进不去。

`persist` 的那段复制是同步做的，就发生在 `FinishMapping` 的处理过程中，没有单独的「保存中」窗口。

## `persist` 的两种结果

`FinishMappingRequest` 只有一个业务字段 `persist`，它决定结束之后地图还在不在：

| `persist` | 行为 | 返回 |
|---|---|---|
| `true` | 把实时缓冲写入仓库，并设为当前地图 | `map_identifier` |
| `false` | 只结束会话，栅格留在内存缓冲 | `map_identifier`（但不进仓库） |

$$
\text{catalog}\leftarrow\text{catalog}\cup\{m\}\iff \text{persist}=\text{true}
$$

`persist: false` 的用途是「建完马上用，不必留档」——例如临时换场景做一次标定。选了它之后
`ListMaps` 里看不到这张图，但 `GetMap` 仍能从实时缓冲读到。

## 仓库组

六个方法都是纯 CRUD，没有中间状态：

| 方法 | 关键字段 | 返回 |
|---|---|---|
| `ListMaps` | — | `MapSummary[]`：标识、名字、分辨率、宽高、是否当前 |
| `GetMap` | `map_identifier` / `map_name` | `OccupancyGrid` |
| `GetMapMetadata` | 同上 | `MapMetaData` + 标识 |
| `SaveMap` | 标识、名字、`map`（空 = 存当前缓冲） | 标识 |
| `DeleteMap` | 仅 `map_identifier` | `Status` |
| `SetCurrentMap` | 仅 `map_identifier` | `Status` |

两处不一致要注意：`DeleteMap` 与 `SetCurrentMap` **只接受标识**，没有 `map_name` 别名；而
`GetMap` / `GetMapMetadata` 两者都接受。删图或切图时用名字会失败。

`SaveMap` 的 `map` 字段留空等于「保存当前 SLAM / 活动缓冲」，这是唯一一个把实时缓冲写进仓库的
显式入口——与 `FinishMapping(persist: true)` 的效果重叠，但前者不需要处于建图会话中。

## 标识解析

三个存储方法共享同一个解析顺序：

$$
\text{key}(m)=\begin{cases}
\texttt{map\_identifier} & \text{非空}\\
\texttt{map\_name} & \text{否则}\\
\text{当前地图} & \text{两者都空}
\end{cases}
$$

| 情形 | 结果 |
|---|---|
| 只给标识 | 精确命中 |
| 只给名字 | 按别名命中 |
| 都不给 | 落到「当前地图」 |
| 标识与名字都给 | **标识优先**，名字被忽略 |

最后一行是持久化配置里最容易出错的地方：如果保存时写的是名字，而用户后来改了名字，标识还在、
名字已失效。配置里应当存 `map_identifier`。

## 实现要点

读源码时有三件事和接口文档给人的印象不同，都会直接影响客户端的写法。

**仓库是进程内的。** `catalog_` 是 `MapServiceStub` 的普通成员，`FinishMapping(persist: true)` 与
`SaveMap` 把栅格放进这张表就结束了，`bridge/` 下没有任何把地图写到磁盘的代码。进程重启后
`ListMaps` 返回空表，`GetMap` 也读不到旧图。需要跨重启保留，得在别的层面上落盘（例如建图任务
自己的 `--save_state_filename` 或由外部保存 `OccupancyGrid`）。

**两份状态不互通。** `session_state_` 只被 `StartMapping`、`FinishMapping`、`CancelMapping` 三个
RPC 改写；`GetMappingStatus` 原样返回它。下游任务失败时，`MappingStub` 会在 `FinishMapping` 的
响应里报 `FAILED`，但不会回写 `session_state_`。于是出现这样的组合：

| 现场 | `GetMappingStatus` | 任务实际 | 后果 |
|---|---|---|---|
| 建图任务崩了 | `MAPPING_STATE_MAPPING` | 已失败 | 再调 `StartMapping` 一直返回 1100 |
| 调过 `FinishMapping` | `IDLE` | 已结束 | 正常 |
| 调过 `CancelMapping` | `IDLE` | 可能仍在跑 | 桥以为结束了，任务侧未必停 |

第一行是最常见的死锁式困惑：修法是失败后显式发一次 `FinishMapping`（会得到 `INVALID_ARGUMENT`）
或 `CancelMapping`（强制回 `IDLE`），把桥的账平掉再重开。

**1100 承担了两个意思。** `MAPPING_BUSY` 既用于「已在建图」，也用于「建图失败」——
`MappingTraits::ConvertFromFeedback` 把任务失败翻译成同一枚状态码加 `mapping failed` 文案。
客户端按状态码分支时，必须再看 `status.message` 或响应里的 `state`，只看 1100 会把失败当成忙等。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[StartMapping] --> B{session = MAPPING?}
  B -->|是| Z[MAPPING_BUSY 1100]
  B -->|否| C[会话开始，读 /map]
  C --> D[FinishMapping]
  D --> E{persist?}
  E -->|true| F[写仓库 + 设为当前]
  E -->|false| G[只结束会话]
  F --> H[ListMaps / GetMap]
  G --> H

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class F,G process
  class A,Z,C,D,H data
  class B,E decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

实时地图从 `/map` 通道进来，缓存成一份 `live` 缓冲；仓库是一张按标识索引的表。两条路径只有在
`persist` 或 `SaveMap` 时才交汇。这也是为什么 `GetMap` 可以「仓库没有就读实时缓冲」——它的回退
目标就是这份缓冲。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `FinishMapping.persist` | bool，false | 是否写入内存仓库 | 置 true 也只写内存；重启后同样消失 |
| `StartMapping.map_name` | string | 地图别名 | 只给名字时改不了名，标识才是主键 |
| `SaveMap.map` | `OccupancyGrid` | 留空 = 存当前缓冲 | 传了旧栅格会覆盖当前内容 |
| `MappingStatus.progress` | optional float | 建图/保存进度 | 未设表示未知，不是 0 |

`progress` 又是那个 `optional` 约定：未设置表示「暂时未知」。用 0 当「没进度」会让进度条在
`SAVING` 阶段突然回到 0。

## 使用指南

一次完整的建图与落盘：

```bash
grpcurl -plaintext -d '{"map_name": "floor-3", "goal_id": "m-001"}' \
  localhost:5005 automsgs.rpcs.mapping.MapService/StartMapping
# … 遥控或导航走一圈 …
grpcurl -plaintext -d '{"persist": true}' \
  localhost:5005 automsgs.rpcs.mapping.MapService/FinishMapping
```

`FinishMapping` 返回的 `map_identifier` 是后续所有操作的键，务必保存下来。

切换作业地图：

```bash
grpcurl -plaintext -d '{"map_identifier": "<上一步返回的标识>"}' \
  localhost:5005 automsgs.rpcs.mapping.MapService/SetCurrentMap
```

排查「地图不见了」的固定顺序：

```text
1. ListMaps 里有没有这条记录     → 没有说明 finish 时 persist 为 false
2. GetMap 能否读到栅格           → 能读但列表没有，说明还在实时缓冲
3. 名称是否被改过                → 只存了名字的配置会失效
4. SetCurrentMap 是否指向它      → 定位与规划用的是「当前」地图
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `MAPPING_BUSY`（1100） | 已有建图会话 | 先 `CancelMapping` |
| `INVALID_ARGUMENT` `no active mapping` | 未开始就结束 | 补 `StartMapping` |
| 建图完成但列表里没有 | `persist` 为 false | 重新 `FinishMapping` 或 `SaveMap` |
| 存的地图重启后消失 | 同上，未落盘 | 置 `persist: true` |
| `DeleteMap` 找不到 | 传了名字 | 改用 `map_identifier` |
| 切图后定位跳变 | `SetCurrentMap` 后未重定位 | 切图后需重新设初始位姿 |
| 进度条回 0 | `SAVING` 阶段 `progress` 未设 | 看 `state` 而非 `progress` |

倒数第二条会被忽略：切换当前地图不触发自动重定位，因为新图与原图的坐标系可能完全不同。

## 小结

十个方法两组：会话组有中间状态（`MAPPING` / `SAVING`），仓库组是纯 CRUD。两处不对称要记住——
开始重复报 1100、结束越界报 2；删图与切图只接受标识。`persist` 决定地图是否进仓库，标识才是
长期引用，名字只是别名。

## 延伸阅读

- 状态码分段：[公共类型](03_common_types.md)
- 建图结果如何被定位使用：[定位架构](../../06_Localization/05_architecture.md)
- 代价地图与栅格：[代价地图](../../07_Map/03_costmap2d.md)
