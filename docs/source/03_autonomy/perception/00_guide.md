# 感知指南

感知把传感器数据变成框、掩码、深度和障碍格。能直接影响导航的输出只有障碍点。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 看有哪些能力 | [感知概览](01_overview.md) |
| 跑通检测或深度模型 | [感知快速开始](02_quickstart.md) |
| 算阈值、NMS、letterbox | [感知数学原理](03_math.md) |
| 改模型、任务头、通道 | [感知使用指南](04_usage.md) |
| 看组件与 dag 装配 | [感知架构](05_architecture.md) |
| 看传感器数据怎么进管线 | [传感器管线](06_sensor_pipeline.md) |
| 跑视觉检测 | [视觉检测](07_vision_detection.md) |
| 让障碍点进代价地图 | [障碍感知](08_obstacle_perception.md) |
| 细化深度 | [深度细化](09_depth_estimation.md) |
| 看默认开了哪些任务 | [感知基础任务](10_base.md) |
| 跟目标、把路径交给控制器 | [跟随](11_follow.md) |
| 看探索的感知接口 | [探索的感知侧](12_exploration.md) |
| 接多传感器观测 | [探索任务的多传感器观测入口](13_multisensor_observation.md) |
| 接冻结 DeFM 深度特征 | [冻结 DeFM 深度特征](14_defm_depth_features.md) |
| 把栅格切成房间 | [房间分割](15_room_segmentation.md) |
| 从点云出三维框 | [激光 3D 检测（CenterPoint）](16_lidar_centerpoint.md) |
| 做跨帧跟踪 | [目标跟踪](17_tracking.md) |
| 对照主流感知栈 | [感知综述](18_survey.md) |

默认栈 `perception.pb.txt` 只开检测与跟踪。全量配置 `yolo_detector.pb.txt` 八项全开。

## 阅读顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["感知概览"] --> B["感知架构"]
  B --> C["视觉检测"]
  B --> D["障碍感知"]
  A --> E["感知使用指南"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,E process
  class C,D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

只关心导航安全时，读完障碍感知即可。输入尺寸必须与模型固定尺寸一致。输出帧名必须与相机帧一致。
