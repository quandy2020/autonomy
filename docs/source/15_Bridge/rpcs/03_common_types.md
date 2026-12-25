# 公共类型

所有 RPC 共用一组基础类型：状态码、标识、位姿与几何。其中状态码最容易出错——仓库里有 **191 个码**，
分两层设计，混用会导致「明明失败却按成功处理」。本页按源码结构拆开讲。

## 问题与适用场景

对外接口只需要十来个粗略原因（忙、参数错、未就绪、超时），但内部诊断需要精确到「哪个控制器
在哪种条件下失败」。用一套码无法同时满足：对外暴露几十个细分码，客户端没法处理；只留粗略码，
现场排查靠猜。仓库的解法是分两层——薄码对外，细码对内。

| 需求 | 用哪层 | 理由 |
|---|---|---|
| 客户端决定重试还是放弃 | 薄码（`rpcs.common.Status`） | 数量少、语义稳定 |
| 现场定位到具体失败点 | 细码（内部 `StatusPb`） | 精确到控制器/规划器/bT 节点 |
| 日志里记一条 | 细码 | 信息量更大 |
| 平台侧做统计 | 薄码 | 分类口径一致 |

## 两层状态码

![状态码分两带：粗码对外、细码对内，分界按谁读它](../images/fig_status_bands.png)

源码注释把设计写得很直接：「(1) THIN CODES — use in rpcs.common.Status / (2) FINE CODES — for internal
StatusPb diagnostics」。两层的分界不是数值大小，而是**谁读它**：

$$
\text{thin}:c<2100\ \wedge\ \text{band}(c)\in\{\text{域面}\},\qquad
\text{fine}:c\ge1000\ \wedge\ \text{band}(c)\in\{\text{内部组件}\}
$$

上排 79 个薄码按域分段，每段都对应一个服务面：

| 段 | 域 | 数量 | 代表码 |
|---|---|---|---|
| 2–99 | common | 8 | `INVALID_ARGUMENT`(2)、`UNAVAILABLE`(3)、`DEADLINE_EXCEEDED`(4) |
| 100–199 | navigation | 6 | `NAVIGATION_BUSY`(105)、`NAVIGATION_NO_PATH`(104) |
| 200–299 | vehicle | 4 | `VEHICLE_LOW_BATTERY`(200) |
| 300–399 | task surface | 4 | `TASK_ALREADY_RUNNING`(301) |
| 400–499 | speech | 4 | `SPEECH_TIMEOUT`(402) |
| 500–599 | charge | 13 | `CHARGING_BUSY`(504)、`CHARGING_NOT_READY`(507) |
| 600–699 | map storage | 4 | `MAP_NOT_FOUND`(600) |
| 700–799 | sensor | 9 | `SENSOR_NOT_FOUND`(700) |
| 800–899 | localization RPC | 4 | `LOCALIZATION_LOST`(800) |
| 900–999 | follow | 4 | `FOLLOW_BUSY`(902) |
| 1100–1199 | mapping process | 3 | `MAPPING_BUSY`(1100) |
| 1200–1299 | teleop | 6 | `TELEOP_BUSY`(1200)、`TELEOP_COLLISION`(1204) |
| 1300–1399 | exploration | 6 | `EXPLORATION_BUSY`(1300) |
| 2000–2099 | system | 4 | `SYSTEM_ESTOP`(2001)、`SYSTEM_ESTOP_CLEAR_DENIED`(2003) |

下排 110 个细码按**内部组件**分段，与域面对应关系不是一一的：

| 段 | 组件 | 数量 | 说明 |
|---|---|---|---|
| 1000–1099 | control | 23 | `CONTROL_COLLISION`(1014)、`CONTROL_MISSED_PATH`(1018) 等 |
| 3000–3099 | localization / TF | 3 | `LOCALIZATION_NOT_READY`(3002) |
| 4000–4099 | recovery | 9 | `RECOVERY_IMPASSABLE`(4008) |
| 4500–4599 | recovery primitives | 19 | `SPIN_*`(4500–4503)、`BACK_UP_*`(4510–4514)、`DRIVE_ON_HEADING_*`(4520–4524) |
| 6000–6099 | planning | 20 | `PLANNING_ERROR` 到 `PLANNING_NO_WAYPOINTS`，再加一条 6099 兜底 `PLANNING_UNKNOWN` |
| 6200–6299 | path smoother | 7 | 平滑器内部失败 |
| 7000–7099 | map / costmap | 4 | `MAP_*` 细码，与 600 段的存储码不同 |
| 8000–8099 | routing | 5 | |
| 9000–9099 | task / BT nav | 15 | 行为树节点失败 |
| 9200–9299 | waypoint following | 5 | |

有四对容易混淆的「同前缀不同层」，源码注释专门标了：

| 薄码 | 细码 | 区别 |
|---|---|---|
| `MAP_*` 600–603 存储 | `MAP_*` 7000+ 代价地图 | 一个管地图仓库，一个管栅格计算 |
| `TASK_*` 300–303 接口面 | `TASK_*` 9000+ 行为树 | 一个管是否有任务在跑，一个管树里哪个节点挂了 |
| `LOCALIZATION_*` 800–803 RPC | `LOCALIZATION_*` 3000+ 定位组件 | 前者是「能不能定位」，后者是「为什么丢」 |
| `MAPPING_*` 1100–1102 建图进程 | 与 600 段地图存储无关 | 一个管会话，一个管文件 |

## 命名约定

三条硬规则，写在枚举头部注释里：

| 规则 | 内容 |
|---|---|
| 无全局前缀 | 不写 `CODE_` / `RPC_`，直接用 `<DOMAIN>_*` |
| 域前缀大写 | `NAVIGATION_`、`CHARGING_`、`TELEOP_` |
| 取消拼 `CANCELLED` | 双 L，不用 `CANCELED` |

最后一条要注意：任务侧 protobuf 里用的是 `DOCK_STATUS_CANCELED`（单 L），而状态码枚举里是
`..._CANCELLED`（双 L）。两处拼写不一致，写字符串匹配时容易漏。

## 成功判定

`rpcs.common.Status` 只有两个字段：`code` 与 `message`。源码注释写明「Success: OK = 0. Unset /
unknown: UNKNOWN = 1」。这条区分很重要：

$$
\text{success}\iff \text{code}=\texttt{OK}=0
$$

只认 0。收到 `UNKNOWN`（1）表示「对端没有填」，不能当成功处理——最常见的原因是服务端只发了
传输层 OK，业务状态没填。

## 标识

四个标识承担不同职责，不要混用：

| 标识 | 产生方 | 生命周期 | 用途 |
|---|---|---|---|
| `goal_id` | 客户端 | 一次任务 | 生命周期方法用它定位目标；留空 = 当前 |
| `cmd_id`（幂等键） | 客户端 | TTL 60 s | 去重，同一 id 重复请求被拒 |
| `request_id` | 客户端 | 一次请求 | 并发场景下匹配响应 |
| `map_identifier` | 服务端 | 长期 | 稳定引用地图；`map_name` 只是别名 |

`map_identifier` 与 `map_name` 的优先级在三个存储方法里都写明「Prefer map_identifier; map_name is
lookup alias when identifier is empty」。名字可改、标识不变，所以持久化配置里应当存标识。

## 位姿与几何

| 类型 | 用途 | 必须带的字段 |
|---|---|---|
| `geometry_msgs/Pose` | 目标点、当前位置 | — |
| `geometry_msgs/PoseStamped` | 带坐标系与时戳的位姿 | `header.frame_id`、`header.stamp` |
| `geometry_msgs/TwistStamped` | 带时戳的速度 | 同上 |
| `sensor_msgs/*` | 传感器原始数据 | `header` 必填 |

所有几何类型都复用 `automsgs.msgs.geometry_msgs`，没有哪个服务自己定义一套 `x/y/z`。这让客户端
可以用同一套解析代码处理所有服务的位姿字段。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[客户端] -->|goal_id / cmd_id| B[桥接准入]
  B -->|薄码| C[Status.code]
  C -->|非 0| D[客户端按域判断]
  B --> E[域 stub]
  E -->|细码| F[内部 StatusPb 诊断]
  F --> G[日志 / 事件包]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,E process
  class C,F,G data
  class A,D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

薄码出现在每个响应的 `status` 字段里；细码不出现在 RPC 响应中，只在日志与事件包里。这条边界决定
了「客户端能自动化处理什么」——它只能看到薄码。

## 常量

这一页没有可调参数，但三个常量会出现在代码里：

| 常量 | 值 | 位置 |
|---|---|---|
| 幂等 TTL | 60 s | `CommandIdempotencyCache` 构造参数 |
| `OK` | 0 | 成功唯一判定值 |
| `UNKNOWN` | 1 | 「未设置」，不是成功 |

## 使用指南

客户端判成功只写一种比较：

```cpp
if (response.status().code() != automsgs::msgs::status_msgs::OK) {
  // 按域细分处理，但绝不当成功
}
```

按码段做重试决策：

| 码段 | 是否可重试 | 理由 |
|---|---|---|
| 2 `INVALID_ARGUMENT` | 否 | 参数错，重试还是错 |
| 3 `UNAVAILABLE` / 4 `DEADLINE_EXCEEDED` | 是 | 瞬时状态 |
| `*_BUSY`（105/504/902/1100/1200/1300） | 是，但需先清场 | 槽位被占 |
| 2001 `SYSTEM_ESTOP` | 否 | 需人工解除 |
| 2003 `ESTOP_CLEAR_DENIED` | 否 | 物理条件未消失 |

「先清场再重试」这条是实践中唯一容易写错的地方：`*_BUSY` 重试前必须 `Cancel` 或 `STOP`，否则会
一直忙。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 业务失败但按成功处理 | 只判了传输层 OK | 判 `status.code() == 0` |
| 把 `UNKNOWN`(1) 当成功 | 对端未填状态 | 只认 0 |
| 重试一直忙 | 未先清场 | 先 `Cancel` / `STOP` |
| 地图引用找不到 | 存了 `map_name` 而非标识 | 改用 `map_identifier` |
| 客户端拼错取消码 | `CANCELED` 与 `CANCELLED` 混用 | 以枚举名为准 |
| 只看薄码定位不到问题 | 薄码只有十来个 | 查日志里的细码 |

## 小结

191 个码分两层：79 个薄码对外（按域分段，每段对应一个服务面），110 个细码对内（按组件分段，
供诊断）。成功只认 0，`UNKNOWN` 不是成功。四个标识各有生命周期，地图要存标识不存名字。命名上
没有全局前缀、取消拼双 L。

## 延伸阅读

- 服务与方法清单：[服务概述](02_service_overview.md)
- 状态码如何被 gate 使用：[双队列与准入](../grpc/02_dual_queue.md)
- 消息与版本的编码规则：[消息模型](../../14_Commsgs/03_schema.md)
