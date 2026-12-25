# 消息体系架构

消息包按域组织，生成流程与两层类型的分工固定；这两点决定了改一个消息要动几处。

## 目录结构

```text
automsgs/proto
 ├── msgs/       295 个文件 · 320 message · 50 enum
 ├── srvs/       18 个文件 · 0 service，只有请求与响应体
 ├── actions/    1 个文件 · 13 action · 53 message
 ├── task/       13 个文件 · 48 message · 23 enum
 └── rpcs/       11 个文件 · 10 service · 74 rpc
```

五类目录对应五种交互形态。任务定义单独成组，因为它描述的是「业务目标」而不是「数据」。

![五个目录的文件数与实体数](images/fig_msgs_five.png)

这张图先纠正一种常见误读：文件数与实体数不是一回事。`srvs/` 有 18 个文件，却没有一条
`service` 语句——服务定义在 `rpcs/`，`srvs/` 只放请求与响应消息。`msgs/` 的 295 个文件里装着
319 个 message 与 50 个 enum，因为部分文件定义多个类型。

## 数据流：生成流程

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  P["proto 源文件"] --> C["protoc"] --> G["生成代码"] --> B["编译进各域"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class G,B process
  class P data
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

生成发生在构建阶段，产物位于构建目录。手改生成代码会在下次构建时被覆盖，因此不视为
可维护做法。

## 两层类型

| 层 | 位置 | 用途 | 代价 |
|---|---|---|---|
| protobuf | `automsgs` | 传输与存储 | 序列化、对象构建 |
| 原生结构体 | `autonomy/transform/geometry_msgs` | 变换计算 | 需要转换 |

变换域用原生结构体，是因为位姿运算在控制周期内被反复调用，protobuf 的对象开销会累积。

## 依赖方向

| 层 | 依赖 |
|---|---|
| 消息定义 | 无（只依赖 protobuf 运行时） |
| 业务域 | 消息定义 |
| 桥接 | 消息定义与外部协议 |

消息定义不依赖任何业务域，这是它能成为公共契约的前提。

## 分组与命名空间

| 层级 | 示例 |
|---|---|
| 目录 | `msgs/nav_msgs/` |
| package | `automsgs.msgs.nav_msgs` |
| C++ 命名空间 | `automsgs::msgs::nav_msgs` |

三层必须一致。不一致的典型表现是编译通过、链接失败，或运行时找不到类型注册。

## 与通信层的关系

| 关注点 | 归谁 |
|---|---|
| 类型定义 | 消息体系 |
| 通道与传输 | 通信层 |
| 序列化时机 | 通信层 |

这条分工意味着一件事：新增消息不需要改通信层，只需重新生成并引用。

## 演进治理

| 规则 | 执行方式 |
|---|---|
| 编号不复用 | 删除字段写 `reserved` |
| 语义变更靠新字段 | 评审时检查 |
| 对外接口与内部分离 | 目录与头文件边界 |

第二条无法自动检查，只能靠评审。这也是本章要写清规则的原因。

## 小结

消息体系是「五类目录 + 一次生成 + 两层类型」。依赖方向单一，命名三层一致，演进靠约定
与评审。

## 延伸阅读

- 字段规则：[消息模型与版本演进](03_schema.md)
- 使用方式：[使用指南](04_usage.md)
- 通信层： [通信层章节](../03_Communication/00_guide.md)

接下来读：[核心消息类型](06_core_msgs.md)。
