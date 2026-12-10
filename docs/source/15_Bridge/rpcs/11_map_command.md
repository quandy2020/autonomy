# 地图命令

`MapService` 有 10 个 RPC，分两组：四个管**建图会话**，六个管**地图仓库**。两组共享同一套标识
规则，但状态与错误码完全不同——把建图当成「存一张图」，是这一章最常见的误解。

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
| `MAPPING_STATE_IDLE` | 1 | 无会话 |
| `MAPPING_STATE_MAPPING` | 2 | 正在建图 |
| `MAPPING_STATE_SAVING` | 3 | 正在落盘 |
| `MAPPING_STATE_FAILED` | 4 | 失败 |
| `MAPPING_STATE_CANCELLED` | 5 | 已取消 |

`SAVING` 独立存在，是因为「建完」与「存完」是两件事：`FinishMapping` 带 `persist: true` 时，栅格
要写进仓库，这段时间状态是 `SAVING`。此时读 `GetMap` 拿到的还是旧内容。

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

## 数据流与接口

```mermaid
flowchart LR
  A[StartMapping] --> B{session = MAPPING?}
  B -->|是| Z[MAPPING_BUSY 1100]
  B -->|否| C[会话开始，读 /map]
  C --> D[FinishMapping]
  D --> E{persist?}
  E -->|true| F[写仓库 + 设为当前]
  E -->|false| G[只结束会话]
  F --> H[ListMaps / GetMap]
  G --> H
```

实时地图从 `/map` 通道进来，缓存成一份 `live` 缓冲；仓库是一张按标识索引的表。两条路径只有在
`persist` 或 `SaveMap` 时才交汇。这也是为什么 `GetMap` 可以「仓库没有就读实时缓冲」——它的回退
目标就是这份缓冲。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `FinishMapping.persist` | bool，false | 是否落盘 | 忘了置 true 时，重启后地图消失 |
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
