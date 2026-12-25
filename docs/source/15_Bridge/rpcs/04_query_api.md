# 查询接口

查询回答「现在什么状态」，不改变系统。它适合轮询与前置检查，不适合跟踪过程。本页把查询面按
三类拆开：系统级状态、域级状态、以及传感器与文件这两类「取数据」的接口。

## 问题与适用场景

一次命令流可能持续几十秒，期间状态变化频繁。若全靠轮询，延迟由轮询周期决定；若全靠订阅流，
断线后又要重连才能对齐。查询接口的作用是「任何时候都能拿到一份自洽的快照」，它是流的兜底，
而不是流的替代。

| 需求 | 用什么 | 理由 |
|---|---|---|
| 能否下发新命令 | `GetActiveGoal` | 非空即槽位被占 |
| 整体是否健康 | `GetHealth` | 含通道、延迟、进程三组明细 |
| 当前位姿 | `LocalizationService/GetPose` | 一元快照 |
| 地图列表 | `MapService/ListMaps` | 无过程 |
| 取一帧图像/点云 | `SensorService/GetSample` | oneof 承载五种类型 |
| 跟踪过程 | 流 | 查询不适合跟过程 |

## 系统级查询

五个方法，按「看得多细」排序：

| 方法 | 返回 | 典型用途 |
|---|---|---|
| `GetCapabilities` | 支持哪些能力 | 平台决定下发什么 |
| `GetStatus` | 粗状态 + 电池 + 紧凑健康 | 状态栏 |
| `GetActiveGoal` | 当前占用槽位的目标 | 判断能否下新命令 |
| `GetHealth` | 完整 `SystemHealth` | 运维排查 |
| `GetRobotFullInfo` | 型号、版本、站点、健康、告警 | 设备清点 |

`GetStatus` 与 `GetHealth` 的差别是字段数量而不是语义：前者带一个「紧凑」的 `health`，注释里
写的是「use GetHealth for full channel/latency lists if heavy」。客户端做状态栏用 `GetStatus`，
做监控面板用 `GetHealth`。

## 域级查询

| 服务 | 方法 | 返回 |
|---|---|---|
| `LocalizationService` | `GetPose` | 当前位姿 |
| | `GetStatus` | 定位状态 |
| `MapService` | `ListMaps` | 地图清单 |
| | `GetMap` / `GetMapMetadata` | 地图内容与元数据 |
| `NavigationService` | `GetStatus` | 导航快照 |
| `ChargeService` | `GetStatus` | 回充快照 |
| `ExplorationService` | `GetStatus` | 探索快照 |
| `FollowService` / `TeleopService` | `GetStatus` | 跟随/遥控快照 |

每个命令类服务都有一个同名的 `GetStatus`，返回类型与该服务流的帧类型相同（例如导航返回
`NavigateResponse`、回充返回 `ChargeResponse`）。这条一致性让客户端可以用同一套解析代码处理
「流里收到的帧」与「主动查到的快照」。

:::{warning}
**类型相同，粒度不同。** 导航的 `GetStatus` 由 `NavigationGetStatusBuilder` 填成
`OK + (RUNNING | IDLE)`，暂停、到达、失败三类在快照里区分不出来；回充的 `ActiveStatus` 同理，
只区分 `RETURNING` 与 `IDLE`。只有探索的 `GetStatus` 走 `GetSnapshot`，返回最近一帧流的完整内容。

所以「断流后用 `GetStatus` 对齐」只适用于「还在不在跑」这一个问题。要恢复精确状态，必须在流断开
前保存最后一帧，或改用状态通道。
:::

## 传感器：四种访问形态

`SensorService` 有九个 RPC，按用途分成四组：

![传感器接口按用途分组，每组方法与其说明](../images/fig_sensor_access.png)

| 组 | 方法 | 说明 |
|---|---|---|
| 目录 | `ListSensors` | 返回 `SensorInfo[]`，含 `sensor_id`/`frame_id`/`type`/`topic` |
| 单帧 | `GetSample` | 一个 `oneof data` 承载五种消息 |
| 参数 | `GetParameters` / `SetParameters` / `SaveParameters` / `LoadParameters` | 键值对，值是字符串 |
| 录制 | `Record`（流）+ `CancelRecord` + `GetRecordStatus` | 一次只允许一个会话 |

`GetSample` 的 `oneof data` 只有五个成员：`Image`、`CompressedImage`、`LaserScan`、`PointCloud2`、
`Imu`。注释明确写了「No per-type GetImage/GetLaserScan RPCs — use GetSample」，也不要指望在这
找占用栅格——「Occupancy grids belong to mapping.proto」。

$$
\text{payload}=\text{oneof}\bigl\{\text{Image},\ \text{Compressed},\ \text{LaserScan},\ \text{PointCloud2},\ \text{Imu}\bigr\}
$$

`prefer_compressed = true` 只对相机有效：若该传感器提供压缩版本则优先返回它。传了但传感器
是激光，不会报错，只是忽略。

参数的四个方法分工明确：`Get`/`Set` 改的是运行期值，`Save`/`Load` 负责落盘与恢复。四个方法的
`sensor_id` 都支持留空——留空表示「所有传感器」，这在大批量配置时方便，也意味着一次 `Set`
可能改到意想不到的设备。

## 录制会话

`Record` 是唯一一个带流的传感器方法，它的帧语义由两个布尔位决定：

| 帧 | `active` | `final` | 含义 |
|---|---|---|---|
| 中间帧 | true | false | 正在录制或上传 |
| 终止帧 | false | true | `SUCCEEDED` / `FAILED` / `CANCELLED` / busy 拒绝 |
| IDLE 快照 | false | false | 没有会话 |

`RecordResponse` 里 `bytes_transferred` 与 `progress` 都是 `optional`：未设置表示「暂时未知」，
**不是 0**。这一点与导航的 `remaining_distance_meters` 同一约定——用 `optional` 区分「值是零」
和「还没有值」。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A[客户端] --> B[GetStatus / GetActiveGoal]
  A --> C[GetHealth]
  A --> D[ListSensors]
  D --> E[GetSample oneof]
  A --> F[Record 流]
  F --> G[CancelRecord]
  A --> H[GetRecordStatus]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,D,E process
  class B,F,G,H data
  class A external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

查询全部是一元调用，除了 `Record`。查询不走独占槽——查状态不会影响当前任务，这是查询与命令的
根本区别。

## 参数

查询类请求不带调节参数，只有几个可选字段改变返回内容。它们都不是配置项，改错只影响这一次调用。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `sensor_id` | string，空 | 指定传感器；空串在查询里匹配不到任何传感器 | 名称拼错回 `SENSOR_NOT_FOUND: unknown sensor_id`，不是空列表 |
| `prefer_compressed` | bool，false | 相机优先返回 `compressed_image` | 该相机没有压缩样本时自动退回原图，不报错 |
| `names` | repeated string，空 | 只取列出的参数；空表示全部 | 名字不在表里会被静默跳过，响应仍是 `OK` 但条数变少 |
| `sensor_ids` | repeated string，空 | `Record` 要录哪些传感器；空表示全部已启用 | 写错一个 id 时该路没有数据，会话本身照样开始 |
| `duration_seconds` | optional float，未设 | 录制时长上限；未设或 0 用实现默认值 | 设太短只录到前几帧，回放时看不到完整过程 |
| `maximum_bytes` | optional uint64，未设 | 录制体积上限；未设或 0 用实现默认值 | 设太小会提前截断，尾部事件缺失 |

两条静默行为最容易误判。`names` 里写错参数名不会报错，只会少返回几项；`prefer_compressed` 拿不到
压缩样本时直接退回原图，响应里的字段名因此与请求不一致。判断有没有拿到，要看响应里实际是哪个
`oneof data` 分支。

## 使用指南

查「现在能不能下命令」：

```bash
grpcurl -plaintext -d '{}' localhost:5005 \
  automsgs.rpcs.system.SystemService/GetActiveGoal
```

取一帧激光：

```bash
grpcurl -plaintext -d '{"sensor_id": "scan_front"}' localhost:5005 \
  automsgs.rpcs.sensor.SensorService/GetSample
```

批量改参数后落盘，两步都要做：

```bash
grpcurl -plaintext -d '{"sensor_id": "cam_front",
  "parameters": [{"name": "frame_rate_hz", "value": "30"}]}' \
  localhost:5005 automsgs.rpcs.sensor.SensorService/SetParameters
grpcurl -plaintext -d '{}' localhost:5005 \
  automsgs.rpcs.sensor.SensorService/SaveParameters
```

只调 `SetParameters` 不调 `SaveParameters`，重启后回到旧值——这是配置类接口的通用陷阱。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `GetActiveGoal` 一直非空 | 上一个任务到达但未取消 | 用对应服务的 `Cancel` |
| `GetSample` 返回空 payload | `sensor_id` 不存在或未启用 | 先 `ListSensors` 核对 |
| 拿到的图是压缩格式 | `prefer_compressed` 为真 | 改传 false |
| 参数改了重启失效 | 只 `Set` 未 `Save` | 补 `SaveParameters` |
| `Record` 返回 busy | 已有录制会话 | 先 `CancelRecord` |
| `progress` 一直 0 | 字段未设（未知），不是零进度 | 看 `state` 与 `active` |
| `GetStatus` 的 health 不全 | 它是紧凑版 | 改用 `GetHealth` |

## 小结

查询面三层：系统级五个方法、域级每个服务的 `GetStatus`、以及传感器与地图两类数据接口。最关键
的两条一致性是「`GetStatus` 返回类型与流帧相同」和「`optional` 字段未设表示未知而非零」。传感器
只有四种访问形态，取数据一律走 `GetSample` 的 oneof。

## 延伸阅读

- 完整服务清单：[服务概述](02_service_overview.md)
- 流的通用语义：[流式接口](05_stream_api.md)
- 系统控制与健康模型：[系统控制](06_system_api.md)
- 通道层的健康监视：[autolink 工具](../../18_Tools/06_autolink_tools.md)
