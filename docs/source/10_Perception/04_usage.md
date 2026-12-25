# 使用指南

视觉检测与深度估计的配置结构相同：`engine` 放公共推理参数，`models` 按 id 注册模型，`tasks`
把任务绑到模型与通道；差别只在输出类型。

![7 个模型、8 个任务与 8 条输出通道](images/fig_perception_conf.png)

配置分三段：`engine` 是公共推理参数，`models` 按 id 注册模型文件，`tasks` 把任务类型绑到
模型与通道上。左边是引擎参数与 7 个模型 id，右边是 8 个任务各自对应的通道。

## 视觉检测配置

引擎级参数对所有检测头生效：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `engine.input_width` / `input_height` | uint32，640 × 640 | 网络输入尺寸 | 与导出尺寸不符则精度下降 |
| `engine.confidence_threshold` | float，0.25 | 低于此值丢弃 | 偏低误检多，偏高漏检 |
| `engine.nms_iou_threshold` | float，0.7 | 重叠框合并强度 | 偏低误删相邻目标 |
| `engine.max_detections` | uint32，100 | 单帧输出上限 | 密集场景被截断 |
| `engine.camera_frame` | string，光心帧 | 输出坐标系 | 与位姿投影错位 |

前两项是精度与召回的取舍；第三项在密集场景需要上调；第四项决定极端场景是否被截断。

## 检测头

八个任务共用引擎参数，各自指定模型、通道与预览通道。模型按 id 注册，可以被多个任务
共用——`TASK_TRACK` 用的就是 `detect` 那个模型：

| 任务 | 模型 id | 输出通道 |
|---|---|---|
| `TASK_DETECT` | `detect` | `/perception/onnx/detect` |
| `TASK_SEGMENT` | `segment` | `/perception/onnx/instance` |
| `TASK_POSE` | `pose` | `/perception/onnx/pose` |
| `TASK_CLASSIFY` | `classify`（224） | `/perception/onnx/classify` |
| `TASK_OBB` | `obb` | `/perception/onnx/obb` |
| `TASK_TRACK` | `detect`（复用） | `/perception/onnx/track` |
| `TASK_SEMANTIC` | `cityscapes` | `/perception/onnx/semantic` |
| `TASK_DEPTH` | `depth` | `/perception/onnx/depth` |

分类头的尺寸与其余不同，配置里单独写了 224；把 640 误用给分类头会得到形状错误。每条
通道还有一个 `/preview` 变体，供 autoviz 直接显示渲染结果，不参与下游计算。

## 深度估计配置

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `model_path` | string，LingBot-Depth ViT-L/14 | 深度网络权重 | 换成别的导出会报输入形状不符 |
| `backend` | string，`onnx` | 推理框架 | 写 `tensorrt` 但没装后端时建会话失败 |
| `execution_provider` | string，`cuda` | 执行设备 | 无 GPU 时不改 `cpu` 会初始化失败 |
| `input_width` / `input_height` | uint32，640 / 480 | 导出尺寸 | 与模型不一致会报形状错误 |
| `num_tokens` | uint32，1610 | 位置编码长度 | 错配会在推理时形状不匹配 |
| `depth_scale` | float，1000.0 | 毫米转米 | 传感器已给米时填 1000 会小一千倍 |
| `min_depth` / `max_depth` | float，0.1 / 6.0 | 有效范围与预览范围 | 只影响有效性与配色，不改模型输出 |
| `mask_threshold` | float，0.5 | 有效区域判定 | 调高掩码收缩，调低混入噪声 |

令牌数必须与导出模型一致：它决定位置编码长度，错配会在推理时形状不匹配。

## 发布开关

| 开关 | 通道 | 用途 |
|---|---|---|
| 预览 | 彩色深度图 | 人工检查 |
| 掩码 | 有效区域 | 下游过滤 |
| 帧 | 原始帧 | 回放 |

预览与掩码可按需关闭：量产部署通常只留深度与掩码，预览用于调试。

## 最小配置示例

下面是 `perception.pb.txt` 的骨架：一个模型、一个检测头。`enabled` 为假时整个组件不启动：

```text
enabled: true
engine {
  backend: BACKEND_TENSORRT
  input_width: 640
  input_height: 640
  confidence_threshold: 0.25
  nms_iou_threshold: 0.7
  max_detections: 100
  class_names: "person"
  camera_frame: "camera_color_optical_frame"

  models {
    id: "person_detector"
    family: MODEL_FAMILY_YOLO
    path: "/workspace/autonomy/src/autonomy/autonomy/perception/conf/yolo26n-detect.engine"
    input_width: 640
    input_height: 640
  }

  tasks {
    kind: TASK_DETECT
    enable: true
    model_id: "person_detector"
    topic: "/perception/base/detections"
  }
}
```

`models.id` 是字符串，可以被多个 `tasks` 共用；`TASK_TRACK` 复用同一模型即可。
`class_names` 只影响类别名映射，不改网络输出。

## 参数

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["输入尺寸"] --> B["深度比例"]
  B --> C["有效范围"]
  C --> D["阈值"]
  D --> E["发布开关"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D,E process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

前两项错会让结果全错，后三项只影响取舍。顺序错了会在错误的尺度上调阈值。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 分类头报形状错 | 用了 640 而非 224 | 按头设置尺寸 |
| 深度差三个数量级 | 比例用了 1 | 改为 1000 |
| 远处深度大面积无效 | 最大深度设得过小 | 按场景调整 |
| 检测框重复 | 抑制阈值过高 | 降低阈值 |
| 相邻目标被删 | 抑制阈值过低 | 提高阈值 |

## 小结

两份配置的共同结构是「引擎参数加模型条目」。调参先定尺寸与比例，再定有效范围与阈值，
最后决定发布哪些输出。

## 延伸阅读

- 预处理细节：[数学原理](03_math.md)
- 推理与后处理：[视觉检测](07_vision_detection.md)
- 深度接入导航：[障碍感知](08_obstacle_perception.md)

接下来读：[感知架构](05_architecture.md)。
