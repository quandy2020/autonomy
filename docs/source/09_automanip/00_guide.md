# Automanip 指南

`automanip` 起 MoveIt 同构的规划与执行服务。默认加载 `test_arm`，动作入口是 `/automanip/move`。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看规划栈分层和主进程部件 | [机械臂操作栈（automanip）](01_manipulation.md) |
| 选 MPC 或轨迹优化求解器 | [Bolza 最优控制子库](02_bolza.md) |
| 编、跑示例、排障 | [构建、示例与排障](03_ops.md) |
| 跑端到端抓取 | [MuJoCo 抓取演示](04_mujoco_demo.md) |
| 装库、写问题、跑 demo | [Bolza 上手与配置](05_bolza_usage.md) |

只做抓取与到点，读完第一页就够。要在线滚动优化再进 `bolza`。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["机械臂操作栈"] --> B["构建、示例与排障"]
  B --> C["MuJoCo 抓取演示"]
  A --> D["Bolza 最优控制子库"]
  D --> E["Bolza 上手与配置"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

规划返回空轨迹时，先查起终点是否在碰撞体内，再改参数。示例要先起 autoviz，再起 demo。

| 相邻章 | 边界 |
|---|---|
| [控制指南](../03_autonomy/control/00_guide.md) | 移动底盘控制律 |
| [可视化指南](../08_autoviz/00_guide.md) | 3D 视图 |
| [仿真指南](../07_autosim/00_guide.md) | 物理仿真 |

## 启动检查

```bash
cmake --preset default
cmake --build build
autolink launch start automanip.launch
```

主进程起来后，规划请求返回的轨迹点数应非零。这是闭环判据。示例先起 autoviz，再起 `cartpole_demo`。建连超时通常是顺序反了，日志会停在等待 `/robot_description`。

下一章：[Autoloop 指南](../10_autoloop/00_guide.md)。
