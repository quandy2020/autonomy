# Perception 工程文档

| 文档 | 内容 |
|---|---|
| [需求与验收](requirements.md) | 功能范围、默认能力、异常语义和验收场景 |
| [架构与数据流](architecture.md) | 模型、任务、引擎、行为及语义拓扑的职责边界 |
| [输入输出与运行配置](interfaces.md) | AutoLink 话题、AutoMsgs 类型、张量契约及启动入口 |
| [房间分割地图结构服务](room_segmentation.md) | 纯 C++ AutoLink Service、automsgs 栅格/GridMap 契约 |
| [ONNX 部署与 Autoviz](onnx_deployment.md) | YOLO26 全任务的部署配置、输入输出和回放 |
| [其余感知模型的 ONNX 部署](remaining_onnx_models.md) | SAM 2、DeFM、FlashOcc、Boxer 和 RRCE 的 C++ 运行与实测 |
| [CenterPoint 3D 检测](../center_point_detector/README.md) | 激光雷达 CenterPoint 的 C++ / ONNX Runtime 部署、与 Autoware 的对照和实测 |
| [LingBot-Depth 深度融合](../depth_estimation/README.md) | RGB-D 深度融合 / 补全的 C++ / ONNX Runtime 部署、与上游的数值对齐和实测 |

文档中的「已有代码」表示源码存在相应路径。「默认启动」表示当前 DAG
与配置已启用该路径。部署可用性还取决于推理后端、模型导出、传感器标定和运行验证。
