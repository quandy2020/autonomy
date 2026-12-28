# 控制指南

控制把路径变成每 50 毫秒一组速度。缺省控制频率 20 Hz。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看加载与选择 | [控制架构](01_architecture.md) |
| 查到点不停、提前停 | [检查器](02_checkers.md) |
| 查起步顿挫 | [速度平滑器](03_velocity_smoother.md) |
| 对比七个控制器 | [控制器总览](04_controller_algorithms.md) |
| 对照 Nav2 | [控制综述](05_survey.md) |
| 看检查器判据 | [目标与进度检查器](checker/index.rst) |
| 看各控制器实现 | [局部控制器](controller/index.rst) |
| 看平滑器实现 | [平滑器实现](smoother/index.rst) |

实际链路是控制器出速度，检查器决定何时结束。平滑器已实现，当前没有接进控制链路。

## 七个控制器

| 控制器 | 特点 |
|---|---|
| Graceful | 转向平顺，参数少 |
| MPPI | 通用，算力需求高 |
| NMPC | 约束表达明确 |
| RPP | 直道好调 |
| Sando | 动态障碍 |
| Policy | 需要训练产物 |
| NeuPAN | 可选，需模型文件 |

`conf/controller.pb.txt` 默认挂载 5 个。`neupan_controller` 被注释掉。RPP 要用得自己加配置行。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["控制架构"] --> B["控制器总览"]
  B --> C["局部控制器"]
  A --> D["检查器"]
  D --> E["速度平滑器"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 量 | 默认 | 含义 |
|---|---|---|
| 控制频率 | 20 Hz | 每 50 毫秒一拍 |
| 失效容忍 | 30 拍 | 连续失败约 1.5 秒后放弃 |
| 零速发布 | 开启 | 停止时显式发零速 |

改频率时同时检查 `model_dt`。机械臂规划见 [机械臂操作栈（automanip）](../../09_automanip/01_manipulation.md)。
