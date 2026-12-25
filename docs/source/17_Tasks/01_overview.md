# 任务概览

任务层是一个进程、一个任务服务器、若干任务实现。本页说明它们的关系与启用方式。

## 组成

| 组件 | 职责 |
|---|---|
| 任务服务器 | 创建、注册、调度任务 |
| 任务接口 | 统一的启动、停止、状态 |
| 任务实现 | 九类业务逻辑 |
| 调度器 | 互斥与抢占 |

四者中「调度器」最少被提及，却决定了多任务能否共存。

![九个任务的开关、通道与调度缺省](images/fig_tasks_nine.png)

这张图纠正两处常见误读：开关的缺省值不在配置文件里，而在 `TaskServer::DefaultOptions()` 的代码里——八个任务默认打开，`manipulation` 没有对应的 `set_enable_*` 调用，必须显式打开。调度器的 `default_task_timeout_sec` 缺省是 `0`，且调度器根本不读这个字段：任务不会自己到期，改成正数也不会。

## 九个任务与开关

| 任务 | 运行开关 |
|---|---|
| 导航 | 启用导航 |
| 跟踪 | 启用跟踪 |
| 遥控 | 启用遥控 |
| 充电 | 启用充电 |
| 建图 | 启用建图 |
| 定位 | 启用定位 |
| 操作 | 启用操作 |
| 探索 | 启用探索桥接 |
| 语音 | 启用语音 |

开关字段是 `task_options.proto` 里的 `enable_*`，由 `TaskServer::DefaultOptions()` 给缺省值：八个为真，`enable_manipulation` 未被设置（proto3 缺省 false）。探索的开关名为 `enable_exploration_bridge`，因为它对接的是规划域的探索能力。

## 任务接口

| 方法 | 作用 |
|---|---|
| 启动 | 接受目标并开始 |
| 停止 | 主动终止 |
| 状态 | 报告进度与结果 |

三者构成最小契约。不同任务的差异在参数与流程，接口保持一致。

## 与编排的关系

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  T[业务任务] --> B[载入行为树] --> E[执行] --> R[回报状态]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class T,B,E process
  class R data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

任务决定「用哪棵树、带什么参数」，编排负责执行。同一任务的流程变化通常只需换树文件。

## 与桥接的关系

| 层 | 面向 |
|---|---|
| 桥接 | 外部命令 |
| 任务 | 业务语义 |

桥接把外部命令翻译成任务请求，任务把请求变成执行流程。两者都不实现算法。

## 状态模型

| 状态 | 含义 |
|---|---|
| 空闲 | 无任务 |
| 执行中 | 有任务在跑 |
| 已暂停 | 任务自己的 `Pause`，调度器不区分 |
| 终态 | 成功、失败、取消 |

互斥槽基于这个模型：空槽直接授予；槽被占时按 `allow_preemption`（未设置即 true）先取消持有者再授予，显式 false 才直接拒绝。细节见[执行模式](06_execution_modes.md)。

## 小结

任务层由服务器、接口、实现、调度器组成，九个任务各有运行开关。状态模型决定互斥与抢占。

## 延伸阅读

- 类型：[任务类型](03_task_types.md)
- 配置：[任务配置](04_configuration.md)
- 执行：[执行模式](06_execution_modes.md)

接下来读：[快速开始](02_quickstart.md)。
