# 感知基础任务

基础任务是同一个检测引擎上的多个输出分支：检测、分割、分类、姿态、旋转框、跟踪、深度、语义。
它们共用 RGB 输入与引擎参数，差在解码分支与输出通道。本页讲清两件事：**两套配置两套话题**，
以及**输出张量的形状与还原公式**。

![默认栈与全量配置的话题命名空间](images/fig_perception_namespaces.png)

最容易踩的一脚在表里：默认栈只发 `/perception/base/*` 的两条，其余六个任务只在全量配置里、
发在 `/perception/onnx/*`。订阅错命名空间不会报错，只是永远收不到。

## 两套配置

| 配置 | DAG | 启用任务 | 话题前缀 |
|---|---|---|---|
| `conf/perception.pb.txt` | `perception.dag` | 检测、跟踪 | `/perception/base/` |
| `conf/yolo_detector.pb.txt` | `yolo_detector.dag` | 八个全开 | `/perception/onnx/` |

两份 DAG 注册的是同一个组件类（`autonomy::perception::yolo::YoloDetectorComponent`），差别只在
`config_file_path` 与 launch 策略（默认栈带 `respawn_limit=3`）。

## 八个任务

| 任务 | 全量配置的话题 | 输出类型 |
|---|---|---|
| `TASK_DETECT` | `/perception/onnx/detect` | `Detection2DArray` |
| `TASK_SEGMENT` | `/perception/onnx/instance` | `Detection2DArray`（含掩码） |
| `TASK_POSE` | `/perception/onnx/pose` | `Detection2DArray`（含关键点） |
| `TASK_CLASSIFY` | `/perception/onnx/classify` | `Classification` |
| `TASK_OBB` | `/perception/onnx/obb` | `Detection2DArray`（旋转框） |
| `TASK_TRACK` | `/perception/onnx/track` | `Detection2DArray`（带身份） |
| `TASK_SEMANTIC` | `/perception/onnx/semantic` | `Image`（mono8 类别图） |
| `TASK_DEPTH` | `/perception/onnx/depth` | `Image`（32FC1 米） |

每条还有 `preview_topic`（`…/preview`），是把结果画回图上的 BGR 图，只给人看。

## 任务声明

每个任务在 `tasks` 列表里声明，字段与缺失后果：

| 字段 | 作用 | 缺失后果 |
|---|---|---|
| `kind` | 选择解码分支 | 任务不运行 |
| `model_id` | 指向 `models` 里的条目 | 启动失败 |
| `topic` | 结果通道 | 没有输出 |
| `preview_topic` | 可视化通道 | 只是看不见，功能正常 |
| `model_path` / `class_names_file` | 权重与类别名 | 权重缺失则启动失败；类别缺失则只有编号 |

配置校验会拒绝两种错误：同一个 `kind` 出现两次，以及 `nms_iou_threshold` 不在 $[0,1]$ 内。

## 输出张量的形状

检测头要求 `output0` 是 `[1, N, 6]`，形状不符时任务直接报错
（`YOLO26 requires output0 shaped [1,N,6]`）。六列的语义是：

| 列 | 含义 | 有效范围 |
|---|---|---|
| 0, 1 | 左上角 $x_1, y_1$（模型输入坐标系） | 有限值 |
| 2, 3 | 右下角 $x_2, y_2$ | 有限值，且 $x_2>x_1,\ y_2>y_1$ |
| 4 | 置信度 | $[\,c_{\min},\ 1\,]$ |
| 5 | 类别编号 | 整数且 $< $ 类别数 |

任一条件不满足，该行被**静默丢弃**，不报错也不计数。所以「输出比预期少」通常不是模型问题，而是
过滤规则把边界框判为无效了。

## 数据流与接口

八个分支共用一次前向与一套预处理，只在解码处分开：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["图像帧"] --> B["letterbox 预处理"]
  B --> C["引擎前向"]
  C --> D["任务解码：按 kind"]
  D --> E["坐标还原到原图"]
  E --> F["结果通道 + preview 通道"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,C,D process
  class A,E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 说明 |
|---|---|---|
| 图像 | BGR 或 RGB，按模型声明 | 通道顺序错会让颜色类任务整体偏移 |
| 引擎参数 | `model_path`、`class_names_file`、`nms_iou_threshold` | 启动时校验，越界即拒绝 |
| 任务声明 | `kind`、`model_id`、`topic` | 同名 `kind` 出现两次直接拒绝 |

| 输出 | 内容 | 消费者 |
|---|---|---|
| 结果通道 | 检测框、掩码、类别图、深度图 | 下游任务或桥接 |
| `preview_topic` | 画好框的图 | 只给人看，不参与决策 |

结果通道与 preview 是两条独立通道：preview 断了不影响功能，结果通道断了才代表感知失效。

## 数学原理

模型输入是 letterbox 后的画布：源图按统一比例 $s$ 缩放，再在两侧补边 $p_x,p_y$ 到固定尺寸。
框要按同一组参数逆变换回原图：

$$
x_{\text{src}}=\operatorname{clamp}\!\left(\frac{x_{\text{model}}-p_x}{s},\ 0,\ W\right),\qquad
y_{\text{src}}=\operatorname{clamp}\!\left(\frac{y_{\text{model}}-p_y}{s},\ 0,\ H\right)
$$

$s$ 是 `scale_gain`（源图到模型输入的缩放比），$p_x$ / $p_y$ 是 `padding_left` / `padding_top`，
$W$ / $H$ 是原图宽高。三者由预处理写入元数据，检测任务只读不改。源码里
这两个方向分别写成 `map(row[0], padding_left, width)` 与 `map(row[1], padding_top, height)`。

用错 $p$ 的表现是「框整体偏移」；用错 $s$ 的表现是「框整体缩放」。两者都不报错。

## 与代价地图的关系

基础任务与代价地图**没有自动连接**。检测结果不会自动变成障碍，必须经过显式转换或由下游组件消费。
这条约定避免把语义目标当成实体障碍——例如把远处的行人框当成近处的墙。

## 参数

引擎参数在 `models` 与 `tasks` 两处，前者管权重，后者管解码：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `model_path` | string，必填 | ONNX 权重路径 | 缺失时启动失败 |
| `class_names_file` | string，可空 | 类别名表 | 为空时输出只有类别编号 |
| `nms_iou_threshold` | double，须在 [0,1] | NMS 的 IoU 门限 | 越界被配置校验拒绝；过大时同物体多框 |
| `conf_threshold` | double，按任务 | 置信度下限 | 过低引入误检，过高漏检小目标 |
| `kind` | enum，必填 | 解码分支 | 同一 `kind` 出现两次被拒绝 |
| `model_id` | string，必填 | 指向 `models` 条目 | 写错启动失败 |
| `topic` / `preview_topic` | string，按任务 | 结果与预览通道 | 与订阅端不一致时收不到 |

两份配置（默认栈与全量）共用同一套字段，差别只在任务数量与话题前缀。

## 使用指南

用组件自己的 launch，并把四个路径变量指对：

```bash
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/perception/yolo_detector/launch
export AUTOLINK_DAG_PATH=$PWD/autonomy:$AUTOLINK_DAG_PATH
export AUTOLINK_CONF_PATH=$PWD/autonomy/perception/yolo_detector:$AUTOLINK_CONF_PATH
export AUTOLINK_LIB_PATH=$PWD/build/autonomy/lib:$AUTOLINK_LIB_PATH
autolink launch start perception.launch        # 默认栈：检测 + 跟踪
autolink launch start yolo_detector.launch     # 全量：八个任务
```

用错入口的表现是「进程起来了但没有对应话题」：通用服务器不加载任务表。

## 失败模式

| 现象 | 先查 | 判据 |
|---|---|---|
| 完全没有输出 | 模型路径、`kind`、相机通道 | 首条日志会指出缺哪一项 |
| 有框但类别全错 | 类别文件与模型是否配套 | 编号对得上、名字对不上 |
| 只收到 base 话题 | 起错 launch | 全量栈走 `/perception/onnx/` |
| 检测数比预期少 | 过滤条件 | 置信度阈值、类别越界、退化框 |
| 深度/语义无输出 | `depth_backend` 是否设对 | 只支持 `DEPTH_BACKEND_YOLO26` |

## 小结

八个任务是同一引擎的分支；默认栈只开两个、走 `/perception/base/`，全量配置开八个、走
`/perception/onnx/`。检测输出固定 `[1,N,6]`，还原公式是 $(x-p)/s$ 再 clamp。与代价地图之间需要
显式转换。

## 延伸阅读

- 引擎参数与模型表： [配置](04_usage.md)
- 预处理与抑制的数学：[数学原理](03_math.md)
- 引擎实现细节：[视觉检测](07_vision_detection.md)

接下来读：[跟随](11_follow.md)。
