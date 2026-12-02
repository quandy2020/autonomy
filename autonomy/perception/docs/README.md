# Perception 工程文档

| 文档 | 内容 |
|---|---|
| [需求与验收](requirements.md) | 功能范围、默认能力、异常语义和验收场景 |
| [架构与数据流](architecture.md) | 模型、任务、引擎、行为及语义拓扑的职责边界 |
| [输入输出与运行配置](interfaces.md) | AutoLink 话题、AutoMsgs 类型、张量契约及启动入口 |
| [ROSE2 地图结构服务](rose2.md) | 纯 C++ AutoLink Service、automsgs 栅格/GridMap 契约 |
| [ONNX 部署与 Autoviz](onnx_deployment.md) | SegFormer / YOLO26 全任务的部署配置、输入输出和回放 |
| [其余感知模型的 ONNX 部署](remaining_onnx_models.md) | MoGe、SAM 2、DeFM、FlashOcc、Boxer 和 RRCE 的 C++ 运行与实测 |

文档中的「已有代码」表示源码存在相应路径。「默认启动」表示当前 DAG
与配置已启用该路径。部署可用性还取决于推理后端、模型导出、传感器标定和运行验证。
