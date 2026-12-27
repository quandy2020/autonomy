# Autodriver 指南

`autodriver` 把配置文件里的传感器与底盘翻译成 autolink 通道，是本栈唯一直接接触硬件的模块。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 底盘指令从哪来、安全门控在哪一层生效 | [底盘驱动与安全门控](01_chassis_hal.md) |
| 配置文件有几个段、每段管什么 | [模块概览与配置](02_overview.md) |
| 怎么编、怎么起、起没起来怎么判断 | [构建、启动与排障](03_ops.md) |
| 换一家厂商底盘要改哪里 | [模块概览与配置](02_overview.md) 的「后端插拔」一节 |
| 接了相机或激光，通道怎么配 | [传感器接入手册](04_sensors.md) |
| 传感器加了但算法层收不到 | [构建、启动与排障](03_ops.md) 的「验证」一节 |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["模块概览"] --> B["底盘驱动与安全门控"] --> C["构建、启动与排障"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B process
  class C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先把配置文件读懂，再看门控条件，最后才动手改后端。倒过来做，会在实机上反复试参数。

## 三页读完能做什么

读完这一章，下面三件事应当可以独立完成，不再需要翻代码：

1. 判断某个传感器是否已在配置里声明，并知道它出现在哪条通道上。
2. 拿到一条底盘不动车的现场，按「配置加载 → 通道建立 → 执行链」三段定位。
3. 接一家新底盘，说清要新增的注册表键与要实现的那个接口。

判断标准很朴素：能不能对着日志说出下一步该看哪一行配置。说不出，说明还停在背概念阶段。

## 与其他章的关系

| 相邻章 | 边界 |
|---|---|
| [02_Run](../02_Run/00_guide.md) | 那里讲整机怎么起，这里只讲驱动进程本身 |
| [04_autolink](../04_autolink/00_guide.md) | 通道协议归它，设备句柄与标定归这里 |
| [07_autosim](../07_autosim/00_guide.md) | 仿真里没有真设备，`stub` 后端替代这一整层 |

改驱动层之前先确认问题不在通道协议：同样是「收不到数据」，订阅名写错远比驱动崩了常见。
