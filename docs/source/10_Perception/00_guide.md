# 感知指南

感知把「传感器看到的世界」变成「决策层能用的量」：目标框、掩码、深度、障碍格。它不参与
控制决策，只提供观测；一旦观测错，规划与控制都会在正确逻辑上做出错误动作。

## 本章解决什么

| 你手上的问题 | 读哪一页 |
|---|---|
| 有哪些感知能力、各自吃什么数据 | 本章「四个子能力」与[感知概览](01_overview.md) |
| 想先跑通一个检测或深度模型 | [快速开始](02_quickstart.md) |
| 阈值、NMS、letterbox 怎么算 | [数学原理](03_math.md) |
| 改模型、改任务头、改通道 | [使用指南](04_usage.md) |
| 组件与 dag 怎么装配 | [感知架构](05_architecture.md) |
| 传感器数据怎么进管线 | [传感器管线](06_sensor_pipeline.md) |
| 障碍点如何进代价地图 | [障碍感知](08_obstacle_perception.md) |
| 探索的感知接口与九条话题 | [探索的感知侧](12_exploration.md) |
| 目标跟丢、跟随路径怎么交给控制器 | [跟随](11_follow.md) |
| 探索时多传感器观测从哪个入口进 | [多传感器观测入口](13_multisensor_observation.md) |
| 冻结的 DeFM 深度特征怎么接 | [冻结 DeFM 深度特征](14_defm_depth_features.md) |
| 栅格地图怎么切成房间 | [房间分割](15_room_segmentation.md) |
| 激光点云怎么出三维框 | [激光 3D 检测（CenterPoint）](16_lidar_centerpoint.md) |
| 跨帧身份与自动跟随 | [目标跟踪](17_tracking.md) |
| 与主流感知栈的取舍 | [感知综述](18_survey.md) |

感知的输出只有一种能直接影响导航：**障碍点**。其余（框、掩码、深度、类别）都要经过转换才能被
规划使用，混淆这两类输出是最常见的误判来源。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["感知概览"] --> B["感知架构"]
  B --> C["视觉检测 / 障碍感知（按需）"]
  A --> D["数学原理"]
  B --> E["使用指南（改模型与任务头）"]
  D --> E

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C,E data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先看概览与架构弄清「哪个组件吃哪种数据、输出到哪条通道」；要换模型或改阈值再看数学原理与使用
指南；只关心导航安全时读完障碍感知即可。

## 主要能力

| 能力 | 输入 | 输出 | 实现 |
|---|---|---|---|
| 视觉检测 | RGB 图像 | 框、掩码、关键点、类别 | YOLO 系列多任务头，见[视觉检测](07_vision_detection.md) |
| 深度细化 | RGB + 原始深度 | 稠密深度与置信掩码 | 结构光/ToF 的补洞与去噪，见[深度细化](09_depth_estimation.md) |
| 激光三维检测 | 点云 | 带朝向的三维框 | CenterPoint，见[激光 3D 检测](16_lidar_centerpoint.md) |
| 障碍感知 | 激光或深度 | 障碍点与代价增量 | 代价地图障碍层 |
| 房间与结构 | 栅格地图 | 房间划分 | 地图结构分析，见[房间分割](15_room_segmentation.md) |

按需启用。**默认栈（`perception.pb.txt`）只开检测与跟踪**；全量配置（`yolo_detector.pb.txt`）八项全开，
两者话题前缀也不同（`/perception/base/` 与 `/perception/onnx/`）。启用越多，算力占用越高——
八个头全开意味着七个模型各建一个会话，详见[感知架构](05_architecture.md)与[基础任务](10_base.md)。

## 数据流

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  CAM["相机"] --> PRE["预处理：letterbox / 归一化"]
  PRE --> DET["检测网络"]
  DET --> O1["框与掩码"]
  PRE --> DEP["深度网络"]
  DEP --> IMG["深度图"]
  IMG --> PCD["点云"]
  PCD --> OBS["障碍层"]
  SEN["传感器"] --> OBS
  OBS --> CM["代价地图"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class CAM,SEN entry
  class PRE,DET,DEP,IMG,PCD,OBS process
  class O1,CM data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

两条并行支路：图像支路给语义，深度与激光支路给几何。两者在代价地图汇合。

## 选型判断

| 想知道 | 看哪页 |
|---|---|
| 是什么 | 视觉检测 |
| 多远 | 深度估计或激光 |
| 能否通行 | 障碍层 |
| 进哪个房间 | 房间结构 |

四个问题对应四类输出。多数导航只需前三个；房间结构用于任务级语义。

## 三个关键约束

| 约束 | 内容 | 违反后果 |
|---|---|---|
| 分辨率一致 | 输入尺寸与模型固定尺寸一致 | 精度骤降或形状报错 |
| 坐标系一致 | 输出帧名与相机帧一致 | 观测无法投影到地图 |
| 时间戳一致 | 图像与位姿时间差可控 | 观测与地图错位 |

第一条在部署时最容易错：模型导出为 640×480，输入却是 1280×720，网络仍能运行但结果失真。

## 常见误区

**误区一：以为检测置信度高就等于观测可靠。**
置信度是模型内部的判断，与几何一致性无关。框投到地图上是否落在障碍附近，才是可靠性的
判据。

**误区二：以为深度估计可以替代激光。**
单目深度的尺度依赖训练分布，远距离误差大。它适合补盲区，不适合替代测距。

**误区三：以为启用所有检测头更安全。**
每个头都是一次推理。多开会让单帧耗时成倍增长，反而降低反应速度。

**误区四：以为感知与规划无关。**
感知输出的坐标系、单位、有效范围都会影响规划。错一个，规划就在错误地图上工作。

## 自检清单

- [ ] 能说出四个子能力各自的输入输出
- [ ] 知道输入分辨率必须与模型导出尺寸一致
- [ ] 知道输出帧名必须与相机帧一致
- [ ] 能区分「语义错误」与「几何错位」两类问题
- [ ] 知道如何判断一个检测头是否真的在运行

## 小结

感知的主线是「图像给语义、激光与深度给几何、障碍层给通行性」。三个一致性（分辨率、
坐标系、时间戳）决定输出能不能被下游使用。

## 延伸阅读

- 能力边界：[概览](01_overview.md)
- 跑通一条链路：[快速开始](02_quickstart.md)
- 网络与推理：[视觉检测](07_vision_detection.md)
- 下一章：[Prediction 轨迹预测](../11_Prediction/00_guide.md)
