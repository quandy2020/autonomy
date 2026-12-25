# 外部资源

二次开发常用的外部资源按「怎么用」分类，不评价好坏。

## 四类资源

| 类型 | 用途 |
|---|---|
| 上游仓库 | 对照实现细节 |
| 论文与规范 | 理解算法与协议 |
| 公开数据集 | 验证定位与感知 |
| 工具链文档 | 构建与调试 |

## 上游仓库

| 用途 | 方法 |
|---|---|
| 对照算法 | 看同名模块的实现差异 |
| 排查异常 | 看上游是否已知问题 |
| 迁移参考 | 看参数命名与默认值 |

第二条最省时间：多数「诡异行为」在上游 issue 里已有讨论。

## 论文与规范

| 主题 | 看什么 |
|---|---|
| 定位 | 图优化与扫描匹配 |
| 控制 | 采样型模型预测控制 |
| 通信 | 实时消息同步与延迟分析 |

读论文的目的通常是「知道边界条件」，而不是复现公式。

## 数据集

| 类型 | 典型用途 |
|---|---|
| 室内激光 | 建图与定位回归 |
| 视觉惯性 | 视觉 SLAM 验证 |
| 大规模场景 | 仿真与探索 |

选数据集先看传感器配置是否与目标平台一致，再看规模。

## 工具链文档

| 工具 | 用途 |
|---|---|
| 构建系统 | 预设与导出 |
| 序列化框架 | 字段与兼容性 |
| 推理运行时 | 模型转换与后端 |

## 记录方式

| 项 | 记什么 |
|---|---|
| 论文 | 主题与结论边界 |
| 数据集 | 传感器配置与规模 |
| 工具 | 版本与用途 |

第二条要记清传感器配置：同样的激光数据集，线数与安装高度不同，结论不可直接迁移。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["先读规范与综述"] --> B["再读实现论文"]
  B --> C["最后查数据集细节"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B process
  class C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

顺序倒过来时，容易在没有边界条件的情况下套用公式或参数，得到看似合理但不可迁移的结论。

## 小结

资源分四类：上游仓库、论文规范、数据集、工具文档。使用原则是「带着问题查」，而不是通读。

## 延伸阅读

- 数据集细节： [开发工具章节的数据集发布](../18_Tools/08_datasets.md)
- 定位： [定位章节](../06_Localization/00_guide.md)
- 通信： [通信层章节](../03_Communication/00_guide.md)

接下来读：[相关链接](06_links.md)。
