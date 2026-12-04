# 架构与数据流

## 代码分层

| 目录 | 职责 |
|---|---|
| `yolo_detector/` | YOLO RGB 组件：engine / inference / models / tasks / proto / conf / dag / launch |
| `uast_tracker/` | UAST 深度跟踪组件 |
| `room_segmentation/` | 地图结构服务 |

`yolo_detector/engine/pipeline.hpp` 定义进程内流水线接口。默认 `TaskPipeline`
读取 `model_id`。`YoloDetectorComponent` 加载 conf 里所有启用的 `tasks`；
Detect 与 Track 在同一模型时复用本帧检测。
`libbase_component.so` 仍注册 `autonomy::perception::base::Component`。
`room_segmentation` 仍是独立服务进程。

## 实时图像感知

```mermaid
flowchart LR
  RGB["/camera/color/image_raw"] --> YOLO["yolo_detector"]
  YOLO --> Tracks["/perception/base/tracks"]
  YOLO --> DepthTopic["/perception/base/depth"]
  YOLO -. 可选 .-> Semantic
```

默认 `perception.launch` 加载一个 `YoloDetectorComponent`。裁剪方式：在 conf 里关闭对应 `tasks`。

| Component | class_name | 默认输入 | 默认输出 |
|---|---|---|---|
| YOLO | `yolo::YoloDetectorComponent` | RGB | detect / track / depth / 其它已启用 task 话题 |

## 地图语义链路

```mermaid
flowchart LR
  Map["SLAM OccupancyGrid"] --> RRCE["RRCE 推理服务"]
  RRCE --> Room["地图系房间轮廓与旋转矩形"]
  T["已准备的 Boxer 输入张量"] --> B["Boxer 推理服务"]
  B --> O["Detection3DArray"]
  Room --> Snap["调用方维护 RoomSnapshot 和地图版本"]
  Snap --> A["房间归属"]
  O --> A
  A --> Membership["检测索引 → room_id"]
```

当前 RRCE 和 Boxer 结果通过服务响应返回。调用方负责地图更新触发、
房间 ID 生命周期、Boxer 输入准备和图像位姿对齐。房间归属用原始轮廓，
旋转矩形用于显示或粗匹配。当前服务没有自动订阅 SLAM 地图，也没有发布
`SceneGraphDelta`。

## 与探索的边界

最终集成中，距离传感器驱动 FAR 的可见图。语义服务独立运行，为房间和物体
提供可重建的标注。TARE 消费几何可达性与可选房间标注，将前沿按房间聚合并排序，
再由 FAR 到达候选目标。标注缺失时继续使用几何前沿。按照这个依赖方向，
FAR 无需链接 RRCE 或 Boxer，也无需等待语义结果。

房间级 TARE、可见图语义叠加、动态行人接线和跨帧融合属于后续集成。
已有探索入口不代表已启用这些语义功能。
