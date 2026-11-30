# Perception 工程文档

| 文档 | 内容 |
|---|---|
| [需求与验收](requirements.md) | 功能范围、默认能力、异常语义和验收场景 |
| [架构与数据流](architecture.md) | 模型、任务、引擎、行为及语义拓扑的职责边界 |
| [输入输出与运行配置](interfaces.md) | AutoLink 话题、AutoMsgs 类型、张量契约及启动入口 |
| [ROSE2 地图结构服务](rose2.md) | 纯 C++ AutoLink Service、automsgs 栅格/GridMap 契约 |

文档中的「已有代码」表示源码存在相应路径。「默认启动」表示当前 DAG
与配置已启用该路径。部署可用性还取决于推理后端、模型导出、传感器标定和运行验证。
