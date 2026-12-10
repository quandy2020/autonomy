# Perception Base

出 `/perception/base/*` 检测/跟踪话题，或按配置启用 YOLO26 深度/语义。

目录 `autonomy/perception/yolo_detector/`：共享 RGB 加载，任务在 `tasks/<name>/`。配置 `proto/perception.proto` 的 `repeated tasks`；权重不进 git。

| 任务 | `kind` | 话题 |
|------|--------|------|
| 检测 | `TASK_DETECT` | `/perception/base/detections` |
| 分割 | `TASK_SEGMENT` | `/perception/base/masks` |
| 分类 | `TASK_CLASSIFY` | `/perception/base/classification` |
| 姿态 | `TASK_POSE` | `/perception/base/poses` |
| 旋转框 | `TASK_OBB` | `/perception/base/obb` |
| 跟踪 | `TASK_TRACK` | `/perception/base/tracks` |
| 深度 | `TASK_DEPTH` | `/perception/base/depth` |
| 语义 | `TASK_SEMANTIC` | `/perception/base/semantic` |

默认 `perception.pb.txt` 只开检测和跟踪。YOLO26 深度与 Cityscapes 语义在 `yolo_detector.pb.txt`，`depth_backend` 必须是 `DEPTH_BACKEND_YOLO26`。

Detect 输出约定：`output0 [1,max_det,6]` = x1,y1,x2,y2,score,class。

- 与 **costmap** 无自动连接。  
- 开任务前确认 engine 已导出。  
- 启动用 yolo_detector DAG/launch，**不是** `PerceptionServer`。

### 常见坑

| 现象 | 先查 |
|------|------|
| 无输出 | 模型路径、task kind、相机 topic |
| 与 network 文档混读 | Base 已包业务；network 是底层引擎 [视觉检测与 ONNX 推理](07_vision_detection.md) |

细节：`autonomy/perception/yolo_detector/README.md`。
