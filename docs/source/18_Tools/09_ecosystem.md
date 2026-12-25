# 周边包入口

`src/autonomy/` 下并排躺着一组包，各自解决一类问题。它们**都在同一个 checkout 里**，不是分开发布
的外部依赖——区别只在构建方式与依赖方向。本页给入口、构建方式与「该去哪个包」。

![八个可编包、一套部署与一个闭环](images/fig_eco_layers.png)

读这张图记住两件事：工具类（上层四个）**不依赖** `autonomy`，它们只依赖契约与通道；只有
`autoloop` 是双向的——数据往上走，权重往下灌。

## 八个包

| 包 | 构建 | 定位 | 入口 |
|---|---|---|---|
| `automsgs` | CMake | 公共契约：消息、服务、动作、任务接口、gRPC | `automsgs/proto/` |
| `autolink` | CMake | 通道运行时、调度、CLI、录制回放 | `autolink/autolink/` |
| `autonomy` | CMake | 14 个业务域 | `autonomy/<domain>/` |
| `autoviz` | CMake（`BUILD_AUTOVIZ`） | 桌面可视化 | `autoviz/autoviz/` |
| `autosim` | Python | 仿真后端与传感器桥 | `autosim/autosim/` |
| `automanip` | CMake | 机械臂与足式的操作栈 | `automanip/` |
| `autodriver` | CMake | 底盘与传感器驱动 | `autodriver/` |
| `autoloop` | CMake | 数据闭环：上行采集、云端治理、模型回灌 | `autoloop/` |

另有 `ansible/`（纯剧本，不产出二进制）与 `autocmake/`（构建辅助，不是业务包）。

## 依赖方向

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  D["autonomy 各域"] --> L["autolink"]
  L --> M["automsgs"]
  T["autoviz · autosim<br/>automanip · autodriver（按需）"] --> L
  T --> M

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D process
  class L,M,T external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

箭头表示「左边被右边依赖」。三条规则：

| 规则 | 含义 |
|---|---|
| 契约在最底层 | 改 `automsgs` 会波及所有包，加字段要慎重 |
| 工具类不反向依赖业务域 | `autoviz` 不认识 `planning`，只认通道与消息 |
| 业务域不依赖工具 | 裁掉 `autoviz` 不影响 `autonomy` 的构建 |

第二条决定了架构的松耦合：可视化、仿真、操作都是「消费者」，可以单独替换。

## autoloop：唯一的双向链路

autoloop 的读写方向相反：

| 方向 | 内容 | 实现 |
|---|---|---|
| 上行 | 机上旁路采集并上传 | `data_agent`，机上证据进程 `autoloop.recorder` |
| 云端 | 入库 → 转换 → 治理 → 训练 → 发布 | `autoloop/cloud` |
| 下行 | 权重与模型回灌机上 | `model_sync` |

它不替代 `autonomy` 的规划、控制与感知——只是把数据搬出去、把模型搬回来。「训练」这一步发生在
云端，机上只负责采与用。

## 该去哪个包

| 需求 | 去哪 |
|---|---|
| 加消息字段 | `automsgs/proto/msgs/` |
| 加服务或 RPC | `automsgs/proto/rpcs/` 与 `autonomy/bridge` |
| 加命令行子命令 | `autolink/autolink/tools/cli/` |
| 加显示项 | `autoviz/autoviz/plugins/displays/` |
| 加场景或机器人 | `autosim/config/` 与 `autosim/autosim/robot/` |
| 加底盘协议 | `autodriver/` |
| 加装机步骤 | `ansible/roles/` |
| 加数据闭环环节 | `autoloop/robot/` 或 `autoloop/cloud/` |

## 文档分布

| 想看 | 去哪 |
|---|---|
| 消息契约 | 消息章节 |
| 通道与 CLI | 通信章节、工具章节 |
| 可视化 | 可视化章节 |
| 仿真 | 仿真章节 |
| 操作（automanip） | [仓库结构](../01_Instructions/04_repository.md) |

## 失效条件

| 条件 | 现象 |
|---|---|
| 只装了 `autonomy` 却想用 `autoviz` | 找不到可执行文件，因为 `BUILD_AUTOVIZ` 缺省关 |
| 在 `autonomy` 里 import `autosim` | 依赖方向反了，构建不会通过 |
| 改 `automsgs` 字段后只重编一个包 | 其他包仍按旧布局解析，字段错位 |
| 以为 ansible 会编代码 | 它只操作系统，构建仍由 CMake 负责 |

## 小结

七个包同仓并列，构建方式不同：六个 CMake、一个 Python、一个纯剧本。依赖是单向的——契约在底、
工具在旁；只有 autoloop 双向，管数据上行与权重回灌。

## 延伸阅读

- 工具总览：[工具概览](01_overview.md)
- 消息与 RPC： [消息章节](../14_Commsgs/00_guide.md)
- 部署： [安装与部署章节](../02_Installation/00_guide.md)

接下来读：[数据闭环（autoloop）](10_autoloop.md)。
