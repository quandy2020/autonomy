# 消息定义指南

消息是本仓库的公共语言：域与域之间传什么、服务问什么答什么、动作带哪些字段，全部先在
`automsgs` 里定义。定义一旦发布，改动成本会随时间上升，所以这一章的重点是「怎么定、
怎么改」。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 五个目录各装什么、文件数与实体数怎么对应 | [消息体系架构](05_architecture.md) |
| 整体规模与分组 | 本章「规模」与「按主题分组」 |
| 定义写在哪、怎么生成 | [Schema 与生成](03_schema.md) |
| 核心消息字段 | [核心消息类型](06_core_msgs.md) |
| 传感器与地图类消息 | [传感器与地图消息](07_sensor_map_msgs.md) |
| 导航与规划类消息 | [导航与规划消息](08_nav_planning_msgs.md) |
| 某个字段的编号、类型与含义 | [字段参考](fields/index.md) |
| 改字段会不会破坏兼容 | 本章「四个写作原则」 |
| 想和 ROS 消息对照 | [消息定义综述](09_survey.md) |
| 新增一条消息的最短路径 | [快速开始](02_quickstart.md) |

`srvs/` 有 18 个文件却没有一条 `service` 语句——服务定义在 `rpcs/`，`srvs/` 只放请求与响应消息。
把文件数当实体数是这一章最常见的误读。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["消息体系架构"] --> B["按主题分组"] --> C["具体消息页（按需）"]
  A --> D["四个写作原则"] --> E["改字段前的兼容性检查"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D process
  class A,C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次接触只看架构页与分组表；要加字段时先读写作原则，再落到具体消息页。

## 规模

| 类别 | 目录 | 文件数 |
|---|---|---|
| 消息 | `proto/msgs/` | 295 |
| 服务 | `proto/srvs/` | 18 |
| 动作 | `proto/actions/` | 1 |
| 任务 | `proto/task/` | 13 |
| 远程调用 | `proto/rpcs/` | 11 |

合计 338 个 proto 文件。消息占绝大多数，说明绝大多数交互是「传数据」而不是「发命令」。

## 按主题分组

消息按上游生态的习惯分组，数量最多的几组：

| 分组 | 文件数 | 内容 |
|---|---|---|
| `moveit_msgs` | 54 | 机械臂规划与场景 |
| `visualization_msgs` | 34 | 标记与可视化元素 |
| `geometry_msgs` | 32 | 位姿、变换、向量 |
| `std_msgs` | 30 | 时间、头、基础类型 |
| `sensor_msgs` | 28 | 相机、激光、点云、IMU |
| `control_msgs` | 27 | 控制器状态与指令 |

前六组合计 205 个文件，覆盖了日常使用的绝大部分。

## 两层类型

| 层 | 位置 | 用途 |
|---|---|---|
| protobuf | `automsgs/proto` | 跨进程、跨语言传输 |
| 原生结构体 | `autonomy/transform/geometry_msgs` | 变换计算的内部表示 |

第二层只出现在计算密集的变换域：位姿运算用原生结构体避免 protobuf 的对象开销，进出
通道时才转换。

## 四个写作原则

| 原则 | 含义 |
|---|---|
| 只增不删 | 字段一旦发布就保留编号 |
| 语义靠新字段 | 含义变化时新增字段而不是复用 |
| 单位写进注释 | 米、弧度、纳秒显式声明 |
| 时间与帧成对 | 几何数据必须带时间戳与坐标系 |

第三条最容易被忽略：同一个字段在不同消息里用不同单位，会产生极难排查的数量级错误。

## 常见误区

**误区一：以为消息只是数据结构。**
它是接口契约。字段含义变化与类型变化同样具有破坏性。

**误区二：以为删字段没关系。**
编号会被复用，旧设备解析新消息时字段错位。

**误区三：以为自建消息更快。**
已有分组覆盖绝大多数语义，自建消息的成本在跨域协作时才显现。

**误区四：以为 protobuf 不需要兼容性设计。**
编解码兼容不等于语义兼容。

## 自检清单

- [ ] 知道四类定义（消息、服务、动作、远程调用）的数量级
- [ ] 知道两层类型的差异与位置
- [ ] 能说出「只增不删」的具体做法
- [ ] 知道几何数据必须带时间戳与坐标系
- [ ] 知道改语义为什么不等于改字段名

## 小结

消息定义是接口契约。规模上以消息为主，结构上分 protobuf 与原生两层，演进上只增不删、
语义靠新字段。

## 延伸阅读

- 分组全貌：[概览](01_overview.md)
- 怎么新增一条：[使用指南](04_usage.md)
- 架构：[架构设计](05_architecture.md)
- 下一章：[Bridge 通信桥接](../15_Bridge/00_guide.md)
