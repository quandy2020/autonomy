# 消息体系综述

几何、基础与传感三类分组已成熟；导航、规划、视觉常用字段齐全；可视化标记与车辆/点云适配
只有定义。联调按成熟度推进，碰到后两组先确认转换是否存在。

![四层分组的成熟度与联调顺序：几何与基础先行，可视化最后](images/fig_msgs_survey.png)

## 与主流的对应

| 项 | 本仓库 | 主流 |
|---|---|---|
| 格式 | protobuf | IDL |
| 分组 | 同名分组 | 同名分组 |
| 传输 | 自有通道 | DDS |
| 服务与动作 | proto 定义 | IDL 定义 |

前两行对齐是有意的：迁移者按名字就能找到对应消息，不必重新理解语义。

## 分组成熟度

| 分组 | 成熟度 | 说明 |
|---|---|---|
| 几何、基础、传感 | 高 | 主体完整，日常使用无碍 |
| 导航、规划、视觉 | 中 | 常用字段完整，边缘字段待补 |
| 可视化标记 | 低 | 部分转换未实现 |
| 车辆、点云适配 | 低 | 仅有定义，尚未接入 |

第三、四行不是缺陷清单，而是使用前的判断依据：涉及这些分组时先确认转换是否存在。

## 联调顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["几何与基础"] --> B["传感"] --> C["导航与规划"] --> D["视觉"] --> E["可视化"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,D,E process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

按成熟度从高到低推进：前面几组稳定后再动后面几组，问题定位会简单很多。

## 高频映射

| 需求 | 本仓库消息 |
|---|---|
| 位姿与变换 | 几何分组 |
| 激光与图像 | 传感分组 |
| 路径与里程计 | 规划分组 |
| 检测框 | 视觉分组 |
| 标记绘制 | 可视化分组 |

## 已知限制

| 限制 | 影响 |
|---|---|
| 部分标记转换未实现 | 只能在本仓库内使用定义 |
| 部分分组仅有定义 | 需要自行补转换 |
| 命名空间历史上不一致 | 引用时要确认完整路径 |

第三条会表现为「编译能找到头文件、链接失败」，处理方式是核对 package 与目录。

## 演进原则

| 原则 | 说明 |
|---|---|
| 只增不删 | 编号不复用 |
| 语义靠新字段 | 含义变化新建字段 |
| 对外与内部分离 | 远程调用不暴露内部结构 |

## 失败模式

| 现象 | 说明 |
|---|---|
| 找不到类型 | 分组未编入构建 |
| 字段为空 | 转换未实现 |
| 命名空间报错 | package 与目录不一致 |
| 升级后行为变化 | 复用了已废弃的编号 |

## 小结

消息体系与前三分组成熟度高，后两组仅有定义。联调按成熟度推进，涉及低成熟分组时先确认
转换是否存在。

## 延伸阅读

- 核心类型：[核心消息类型](06_core_msgs.md)
- 传感与地图：[传感器与地图消息](07_sensor_map_msgs.md)
- 架构：[模块架构](../16_Navigator/01_architecture.md)

章末向下：[桥接指南](../15_Bridge/00_guide.md)。
