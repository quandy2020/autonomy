# Autoloop 指南

`autoloop` 做端云数据闭环：机上旁路采集，云端入库训练，再把模型回灌机上。录制进程不发布控制话题。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看闭环分段、机上装了什么 | [数据闭环（autoloop）](01_autoloop.md) |
| 起采集、选回放剖面、做诊断 | [运行、回放与诊断](02_ops.md) |

缺版本四元组的 episode 进 `diagnostics/`，不进训练。断网时采集可停，导航任务本身继续跑。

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

先读数据闭环页，再按命令跑采集与回放。判断故障时先问这段代码跑在机上还是云端。

```bash
autoloop.recorder replay -i ep.mcap --profile mid_stack
autoloop.recorder gate -d ~/.autonomy/records
```

`gate` 在 `valid=false` 时返回非零。日志出现 `admitted=1` 才说明这条 episode 可进训练。

| 相邻章 | 边界 |
|---|---|
| [核心栈指南](../03_autonomy/00_guide.md) | 算法域只被观测 |
| [消息定义指南](../05_automsgs/00_guide.md) | 采集复用同一套消息 |
| [Benchmark 指南](../11_benchmark/00_guide.md) | 评测造场景，这里收现场数据 |

下一章：[Benchmark 指南](../11_benchmark/00_guide.md)。
