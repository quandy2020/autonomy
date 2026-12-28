# Autodriver 指南

`autodriver` 把配置文件里的传感器与底盘翻译成 autolink 通道。算法层只看见消息，看不见厂商 SDK。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 接底盘、看安全门控 | [底盘驱动与安全门控](01_chassis_hal.md) |
| 改 `autodriver_hardware.yaml` | [模块概览与配置](02_overview.md) |
| 编、起、判断有没有起来 | [构建、启动与排障](03_ops.md) |
| 接相机或激光 | [传感器接入手册](04_sensors.md) |

无硬件时把 `chassis.backend` 改成 `stub`，上层代码不用改。`/cmd_vel` 先过安全门控，再交给厂商驱动。`/odom` 由 `RobotState` 派生。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["模块概览与配置"] --> B["底盘驱动与安全门控"] --> C["构建、启动与排障"]
  C --> D["传感器接入手册"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C process
  class D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先读配置，再看门控，最后改后端。收不到数据时，先对通道名，再查驱动。

## 启动前检查

| 项 | 命令 | 期望 |
|---|---|---|
| 配置根 | `echo $AUTODRIVER_PATH` | 指向含 `config/` 的包根 |
| 启动文件 | `ls $AUTODRIVER_PATH/launch` | 有 `autodriver.launch` |
| 底盘状态 | `autolink channel echo /robot_state` | 时间戳递增 |
| 里程计 | `autolink channel echo /odom` | 给速度后位姿连续变化 |

配置加载失败时日志只有一行 `failed to load autodriver config`。这时先查 `AUTODRIVER_PATH`，不要先查底盘。

## 边界

| 相邻章 | 边界 |
|---|---|
| [运行部署指南](../02_Run/00_guide.md) | 整机怎么起 |
| [通信层指南](../04_autolink/00_guide.md) | 通道协议 |
| [仿真指南](../07_autosim/00_guide.md) | 无真设备时用 `stub` |

下一章：[仿真指南](../07_autosim/00_guide.md)。
