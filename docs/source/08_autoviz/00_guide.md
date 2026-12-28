# 可视化指南

先用命令行确认通道有数据，再用可视化看数据对不对。回路里判断用 autoviz。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 三个工具怎么分工 | [可视化概览](01_overview.md) |
| 两分钟内看到画面 | [快速开始](02_quickstart.md) |
| 某种数据显示不出来 | [显示数据类型](03_data_types.md) |
| 改布局、存会话 | [配置说明](04_configuration.md) |
| 消息怎么画到屏幕 | [架构设计](05_architecture.md) |
| 不在车边也要看 | [Foxglove 远程可视化](06_foxglove.md) |
| 和 ROS 组件联调 | [RViz2 与 ROS 2](07_rviz2_ros2.md) |
| 加显示项、注册插件 | [autoviz 使用](08_autoviz.md) |
| 三种方案怎么选 | [可视化综述](09_survey.md) |

## 三种工具

| 工具 | 形态 | 适用 |
|---|---|---|
| autoviz | 桌面程序 | 日常调车、现场部署 |
| Foxglove | 网页，WebSocket | 远程查看 |
| RViz2 | ROS 工具 | 与 ROS 组件联调 |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["可视化概览"] --> B["快速开始"]
  B --> C["显示数据类型"]
  C --> D["配置说明"]
  B --> E["架构设计"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A,B entry
  class C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

第一次只需概览加快速开始。显示不出数据时查数据类型页。显示项按需打开，开太多会掉帧。

```bash
export PATH="$PWD/build/release/bin:$PATH"
autoviz --config autoviz/config/default.autoviz
```

窗口起来后，网格应出现在原点，通道列表应有数据。通道名拼错时显示项不报错，只是空白。对照 `autolink channel list`。

下一章：[Automanip 指南](../09_automanip/00_guide.md)。
