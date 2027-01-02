# 规划实现文档

本目录存放规划插件的实现说明，面向阅读和修改源码。面向部署与选型的手册在 [`docs/source/03_autonomy/planning/`](../../../docs/source/03_autonomy/planning/00_guide.md)。

## 文档集

| 文档集 | 源码 | 说明 |
| --- | --- | --- |
| [FAR Planner](far_planner/README.md) | [`planner/far_planner/`](../planner/far_planner/) | 动态可见图全局规划器 |
| [Behavior Planner](behavior/README.md) | [`behavior/`](../behavior/) | 基于 EPSILON + MARC 的移动机器人交互行为与应急轨迹规划器 |

## 维护约定

| 事实 | 主文档 | 其他页面 |
| --- | --- | --- |
| 目录、文件、命名、通道默认名 | `far_planner/guide/naming.md` | 只引用，不复写全表 |
| 层次、边界、运行时隔离 | `far_planner/guide/architecture.md` | 只保留必要上下文 |
| 轮廓、可见图、路径搜索 | `far_planner/guide/algorithm.md` | 数据流页只保留请求步骤 |
| 一次请求的步骤 | `far_planner/guide/dataflow.md` | 不重复逐步展开 |
| 插件 / 会话 API 与 proto 字段 | `far_planner/api/interfaces.md` | 使用页只列部署必填项 |
| 部署检查、构建、失败模式 | `far_planner/guide/usage.md` | 概述页只给入口 |
| 与原版 FAR 的对应关系 | `far_planner/alignment.md` | 架构页不重复模块对照表 |

修改实现后，先改主文档，再检查概述页中的摘要是否仍准确。
