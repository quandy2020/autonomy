# 可视化指南

可视化的用途不是「好看」，而是**把不可见的状态变成可判断的图像**：位姿对不对、轨迹跟不
跟得上、代价地图是否健康、检测框是否落在目标上。没有可视化，这些判断只能靠日志推断。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 三个工具该怎么分工 | 本章「三种工具」与[可视化概览](01_overview.md) |
| 想先把画面跑出来 | [快速开始](02_quickstart.md) |
| 某个数据类型显示不出来 | [显示数据类型](03_data_types.md) |
| 改布局、存会话、调显示项 | [配置说明](04_configuration.md) |
| 消息进来之后画到屏幕上要走哪几步 | [架构设计](05_architecture.md) |
| 不在车边也要看 | [Foxglove 远程可视化](06_foxglove.md) |
| 要和 ROS 组件联调 | [RViz2 与 ROS 2](07_rviz2_ros2.md) |
| 显示项怎么加、插件怎么注册 | [autoviz 使用](08_autoviz.md) |
| 三种方案的取舍与演进 | [可视化综述](09_survey.md) |

选择标准只有一条：**要在回路里判断，用 autoviz；只需要看，用远程工具。** 远程链路的延迟与降采样
决定了它不适合判断控制细节。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["可视化概览"] --> B["快速开始"]
  B --> C["显示数据类型"]
  C --> D["配置说明"]
  B --> E["架构设计（要加显示项时）"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,D entry
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次只需「概览 + 快速开始」把画面跑出来；显示不出数据时查数据类型页；要自己写显示项再读架构。

## 三种工具

| 工具 | 形态 | 适用 |
|---|---|---|
| autoviz | 桌面程序，纯 C++ 与 Qt | 日常调车、现场部署 |
| Foxglove | 网页，WebSocket 接入 | 远程查看、多端共享 |
| RViz2 | ROS 生态工具 | 与 ROS 组件联调 |

三者不互斥：autoviz 是主力，Foxglove 补远程，RViz2 补生态。

## 三个层次

| 层次 | 看什么 | 工具 |
|---|---|---|
| 原始数据 | 通道内容与频率 | 命令行 |
| 几何关系 | 位姿、轨迹、地图 | autoviz |
| 语义关系 | 检测、分割、任务状态 | autoviz 与 Foxglove |

命令行先确认「有没有数据」，可视化再看「数据对不对」。顺序颠倒会浪费大量时间在配置
显示插件上。

## 显示项的组织

autoviz 用「显示项」组织画面：每个显示项订阅一条通道，负责一种绘制。常用几类：

| 类别 | 例子 | 用途 |
|---|---|---|
| 位姿 | 里程计、位姿数组 | 检查定位 |
| 几何 | 激光、点云、路径 | 检查感知与规划 |
| 地图 | 栅格、代价地图、高程 | 检查建图 |
| 语义 | 检测框、分割掩码 | 检查感知 |
| 状态 | 任务、诊断 | 检查流程 |

显示项按需添加，不是全部打开。打开过多会让帧率下降，反而看不出问题。
