# Autoloop 指南

`autoloop` 是端云数据闭环：机上旁路采集与上传，云端入库、转换、治理、训练、发布，再经模型同步回灌机上。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 闭环有哪几段、机上装了什么 | [数据闭环](01_autoloop.md) |
| 采集会不会拖慢导航 | [数据闭环](01_autoloop.md) 的「旁路采集」一节 |
| 云端产物怎么回到机上 | [数据闭环](01_autoloop.md) 的「模型同步」一节 |
| 采集怎么起、回放剖面选哪个 | [运行、回放与诊断](02_ops.md) |
| 数据传上去了但训练里找不到 | [数据闭环](01_autoloop.md) 的「入库与治理」一节 |
| 断网时任务还能不能跑 | 本页「与其他章的关系」一表 |

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["旁路采集"] --> B["上传"]
  B --> C["云端入库与治理"]
  C --> D["训练与发布"]
  D --> E["模型同步回灌"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

这一章只有一页，但内容横跨两台机器：机上部分在 `autoloop/` 下，云端部分是同目录的
`cloud/`。读的时候始终要问一句「这段代码跑在哪一侧」，两侧的失败表现完全不同。

## 读完能做什么

1. 说清一份数据从采集到能进训练，中间经过几个环节。
2. 判断某个现象是机上没采到、还是云端没入库。
3. 在断网条件下推断闭环哪些环节会停、任务本身会不会受影响。

判断标准：能指着一条链路说「这里断了」，而不是笼统地说「数据没上去」。

## 与其他章的关系

| 相邻章 | 边界 |
|---|---|
| [03_autonomy](../03_autonomy/00_guide.md) | 算法域只被观测，不被 autoloop 修改 |
| [05_automsgs](../05_automsgs/00_guide.md) | 采集复用同一套消息定义，不另立 schema |
| [11_benchmark](../11_benchmark/00_guide.md) | 那里造场景做评测，这里收现场数据 |
