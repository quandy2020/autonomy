# 感知概览

感知域由若干独立组件构成，每个组件是一条推理或几何管线，通过通道输出观测。组件之间不共享
状态，边界、输出类型与同导航栈的关系是选型时唯一要看的三件事。

## 组件清单

| 组件 | 目录 | 输出 | 默认状态 |
|---|---|---|---|
| 视觉检测 | `yolo_detector` | 框、掩码、关键点、分类 | 头按需开启 |
| 深度估计 | `depth_estimation` | 深度图、掩码、预览 | 需模型文件 |
| 中心点检测 | `center_point_detector` | 三维旋转框（5 类），见[激光 3D 检测](16_lidar_centerpoint.md) | 按需 |
| 房间分割 | `room_segmentation` | 房间划分，见[房间分割](15_room_segmentation.md) | 按需 |
| 跟踪 | `minicpm_tracker`、`uast_tracker` | 身份，或直接的控制量，见[目标跟踪](17_tracking.md) | 按需 |

前两项是主力，后三项面向特定任务。

## 视觉组件内部的八个任务头

`yolo_detector` 不是「一个检测器」，而是一个组件里挂 8 个任务头：Detect、Segment、Classify、
Pose、Obb、Track、Depth、Semantic。八个头在同一次 `Proc(RGB)` 里跑完，Detect 与 Track 共用
同一个模型时复用本帧检测结果。

![八个任务头与一次调用的三段](images/fig_perception_heads.png)

左侧每个头对应一个 `TaskKind` 枚举值，右侧是同一次调用里的预处理、推理、后处理。骨架固定，
要裁掉某个头只需在 `conf/yolo_detector.pb.txt` 里把对应的 `tasks { enable: false }`，
不用改代码。

## 输出类型

| 输出 | 数据形态 | 消费方 |
|---|---|---|
| 检测框 | 像素坐标加类别与置信度 | 任务、可视化 |
| 掩码 | 与输入同尺寸的二值图 | 语义地图、避障 |
| 深度图 | 每像素距离 | 点云生成、代价地图 |
| 障碍点 | 世界坐标点集 | 代价地图 |

四类输出里只有「障碍点」直接进入导航。其余用于语义与可视化，需要转换才能被规划使用。

## 与导航栈的关系

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  IMG["图像"] --> DET["检测"]
  DET --> SEM["语义：限速、禁行、目标识别"]
  IMG --> DEP["深度"]
  DEP --> PCD["点云"]
  PCD --> CM["代价地图"]
  LIDAR["激光"] --> CM
  CM --> PLAN["规划"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class IMG,SEM,LIDAR entry
  class DET,DEP,PCD,PLAN process
  class CM data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

三条路径中，中间一条依赖标定：相机与基座的外参错了，点云就会整体偏移。

## 启停策略

| 策略 | 做法 | 代价 |
|---|---|---|
| 全开 | 所有头、所有组件 | 算力高，延迟大 |
| 按任务开启 | 任务下发时启用需要的头 | 需要任务与感知联动 |
| 只留几何 | 关闭视觉，仅激光障碍 | 无语义，但最稳 |

第二项是量产常用做法：巡检时开检测，纯导航时只留几何。

## 观测质量

| 指标 | 含义 | 判据 |
|---|---|---|
| 召回 | 真目标被检出的比例 | 场景内漏检可接受 |
| 误检 | 非目标被判为目标 | 直接影响任务 |
| 定位误差 | 框与真值的位置差 | 影响投影精度 |
| 延迟 | 从采图到输出 | 影响避障反应 |

第三项决定语义能否投影到地图；第四项决定动态障碍能否被及时避让。

## 小结

感知由多个独立组件构成，只有障碍点直接进入导航。启用策略与任务绑定，质量看召回、
误检、定位误差与延迟四项。

## 延伸阅读

- 数据流与线程：[架构](05_architecture.md)
- 传感器接入：[传感器管线](06_sensor_pipeline.md)
- 视觉推理：[视觉检测](07_vision_detection.md)

接下来读：[快速开始](02_quickstart.md)。
