# 视觉检测

视觉检测把一张 RGB 图变成结构化的目标集合。本仓库的实现在
`autonomy/perception/yolo_detector/`，模型是 YOLO26n 系列，一个进程内可同时挂八个任务头，
共享同一次预处理。本页说明从像素到检测结果的四段链路，以及每一段的参数与失效点。

## 问题与适用场景

检测要在几十毫秒内回答三个问题：图里有什么、在哪、有多确定。三者都受预处理影响——缩放
方式不对，框会整体偏移；颜色通道顺序错，类别会全错。模型本身只占链路的一段，另外三段是
工程代码，多数精度问题出在这里。

| 场景 | 结论 | 理由 |
|---|---|---|
| 室内人员检测与跟随 | 首选 `detect` 加 `track` | 同帧检测可复用，跟踪不额外推理 |
| 语义地图构建 | 用 `cityscapes` 头 | 1024×1024 输入的语义分割 |
| 抓取位姿估计 | 用 `pose` 头 | 输出关键点而非框 |
| 货架、堆叠物体的有向框 | 用 `obb` 头 | 1024×1024，输出带角度的框 |
| 精细分类 | 用 `classify` 头 | 224×224，需先裁剪 ROI |
| 无 GPU 的板端 | 用 ONNX 后端 | TensorRT 需要匹配的 GPU 与版本 |

## 数学原理

预处理是等比缩放加填充，称为 letterbox。设原图 $w\times h$，模型输入 $W\times H$，缩放比与
填充量分别为

$$
s=\min\left(\frac{W}{w},\frac{H}{h}\right),\qquad
p_x=\frac{W-sw}{2},\qquad p_y=\frac{H-sh}{2}
$$

像素按 $u'=su+p_x$、$v'=sv+p_y$ 映射，空白处填固定灰度。推理输出的框先减填充再除缩放，
才能回到原图坐标：

$$
u=\frac{u'-p_x}{s},\qquad v=\frac{v'-p_y}{s}
$$

![letterbox 预处理](images/fig_letterbox.png)

1280×720 的图缩放到 0.5 倍后是 640×360，上下各补 140 像素才凑成 640×640。左图的框
$(240,160,400,280)$ 在模型输入里变成 $(120,80,200,140)$。任何一步用错参数，框都会整体
偏移，而且偏移量随图像尺寸变化，很难从结果反推。

解码之后要去重。两个框的交并比为

$$
\mathrm{IoU}(A,B)=\frac{|A\cap B|}{|A\cup B|}
$$

按置信度从高到低遍历，若某框与已保留框的 IoU 超过 `nms_iou_threshold`（默认 0.7）则丢弃。
阈值越低收入框越少；人群与货架场景应同时提高该阈值与 `max_detections`，否则密集目标被误删
或被截断。

推理输入是 `[1,3,H,W]` 的浮点张量，取值 $[0,1]$，由 uint8 RGB 除以 255 得到。通道顺序
必须是 RGB——用 BGR 输入不会报错，只会让类别整体偏错。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[RGB Image] --> B[letterbox + /255]
  B --> C[ONNX / TensorRT 引擎]
  C --> D[解码：框、类别、分数]
  D --> E[NMS]
  E --> F[坐标还原]
  F --> G[Detection2DArray]
  C --> H[分割 / 姿态 / 分类 / 深度头]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,D,E,G,H process
  class F data
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

八个任务头共享同一次预处理，但各自有独立模型文件：

| 任务 | 枚举 | 模型 | 输入尺寸 |
|---|---|---|---|
| 检测 | `TASK_DETECT` | `models/yolo26n.onnx` | 640×640 |
| 跟踪 | `TASK_TRACK` | 复用检测引擎 | 640×640 |
| 实例分割 | `TASK_SEGMENT` | `models/yolo26n-seg.onnx` | 640×640 |
| 姿态 | `TASK_POSE` | `models/yolo26n-pose.onnx` | 640×640 |
| 分类 | `TASK_CLASSIFY` | `models/yolo26n-cls.onnx` | 224×224 |
| 有向框 | `TASK_OBB` | `models/yolo26n-obb.onnx` | 1024×1024 |
| 语义分割 | `TASK_SEMANTIC` | `models/yolo26n-sem-opset18.onnx` | 1024×1024 |
| 深度 | `TASK_DEPTH` | `models/yolo26n-depth.onnx` | 768×768 |

输出通道与类型：

| 输出 | 类型 | 默认通道 |
|---|---|---|
| 检测 | `Detection2DArray` | `/perception/onnx/detect` |
| 跟踪 | `Detection2DArray` | `/perception/onnx/track` |
| 实例掩码 | `Detection2DArray` | `/perception/onnx/instance` |
| 关键点 | `Detection2DArray` | `/perception/onnx/pose` |
| 有向框 | `Detection2DArray` | `/perception/onnx/obb` |
| 分类 | `Classification` | `/perception/onnx/classify` |
| 语义 | `Image` | `/perception/onnx/semantic` |
| 深度 | `Image` | `/perception/onnx/depth` |

前五行都是 `Detection2DArray`：`bind_det` 把检测、掩码、姿态、
有向框、跟踪五个写入器一起绑成同一个消息类型。区别在各自的
`hypothesis` 与附加字段：有向框用 `bbox.center.theta` 存航向，跟踪用 `Detection2D.id` 存跨帧身份。

另外两个消息类型存在但缺省不发：`InstanceMaskFrame` 与 `KeypointFrame`（定义在 `perception.proto`），
它们走各自的 `instance_masks_topic` 与 `keypoints_topic`。发布的 `yolo_detector.pb.txt` 里这两个字段都是空的，
所以默认运行只会在上表八条通道上看到数据；要提取逐像素掩码或逐关键点坐标，
得先在配置里把对应任务的这两个字段填上。

每个通道都有对应的 `preview_topic`，后缀 `/preview`，内容是画好框的调试图。

`yolo_detector.pb.txt` 里共 8 个任务、也就是 8 条 preview 通道，上表每行都有一条。

跟踪头复用检测结果的条件写在 `Model::SharesDetectionWith`：任务为 `TASK_TRACK`、引擎指针
相同、输出名一致、输入尺寸相同，四条同时满足才复用本帧检测，否则单独推理一次。

## 部署资产与格式约定

模型不随源码树分发。SpaceHero 里已部署的资产在 `/workspace/autonomy/data/perception_onnx`，
必须有 `models/` 与 `labels/` 两个目录，进程的工作目录要切到这里，否则配置里的相对路径解析不到。

### 资产校验

`models/yolo/yolo26.sha256` 记录每个图的哈希，原件与兼容图都在里面：

```bash
cd /workspace/autonomy/data/perception_onnx/models
sha256sum -c ../models/yolo/yolo26.sha256
```

类别文件有三条格式硬要求：每行一个名称、行号即类别索引、不能有空行、不能带索引列。检测、实例分割、
跟踪共用 `yolo26n.txt`；分类、有向框、姿态各有自己的表——它们的类别空间与 COCO 检测表不同，混用会让
标签整体错位。

### 三处输出语义容易误读

| 输出 | 真实含义 | 误读后果 |
|---|---|---|
| 深度 | `32FC1`，模型**预测**的米制深度 | 当成实测距离去做避障，薄物体与玻璃会被穿透 |
| 语义 | `mono8` 类别 ID，对应 Cityscapes 训练 ID | 按 COCO 索引解释会整片错类 |
| 有向框 | 缺省 `[cx, cy, w, h, conf, cls, angle]`，`angle` 为弧度 | 旧模型角度在前时要显式开 `obb_angle_first` |

实例分割支持两种图：官方端到端导出的 `output0=[1,N,38]` 加 `output1=[1,32,160,160]`（掩码系数配原型），
以及更早的「框 + 独立概率掩码」模式。两种都能加载，但解码路径不同，换图时要一并确认。

跟踪不需要第八个模型：它复用检测结果与一个 C++ 关联器。**相邻输入的时间戳间隔超过 0.5 s 时会分配
新 ID**——回放慢速数据或断流后重连时，id 跳变属于预期行为。

### 语义图的 opset 兼容

官方语义图默认声明 opset 20。在当前 ONNX Runtime 1.23.2 的 CUDA 执行器里，图内三处 `Resize`
会被分配到 CPU，推理时间线被拉长。仓库提供的兼容图 `yolo26n-sem-opset18.onnx` 只做一件事：
把默认 opset 声明改成 18，节点、权重、输入分辨率、输出协议全都不动。

这条兼容处理**只对哈希匹配的那一版官方文件有效**，不能当作通用降级手段。需要自己生成时：

```bash
python3 <感知目录>/models/yolo/prepare_semantic_opset18.py \
  models/yolo26n-sem.onnx models/yolo26n-sem-opset18.onnx
```

脚本需要 `onnx==1.17.0`，只在准备阶段用一次，不是运行期依赖。想用官方原图就把配置里 `cityscapes`
模型的路径改回 `models/yolo26n-sem.onnx`，接受那三处 `Resize` 落在 CPU 的代价。

### 构建开关

| 开关 | 作用 |
|---|---|
| `AUTONOMY_BUILD_PERCEPTION` | 编感知域 |
| `BUILD_ONNXRUNTIME` | 接入 ONNX Runtime |
| `-DOnnxRuntime_ROOT=<SDK>` | 指定 ONNX Runtime 的位置 |
| `BUILD_AUTOVIZ` | 编可视化，才能看 `/perception/onnx/*/preview` |

少了 autoviz 时结果照发，只是没有预览可看；`BUILD_ONNXRUNTIME` 缺省为 ON，但还要 CMake 真能找到
ONNX Runtime（`OnnxRuntime_FOUND`），否则 ONNX 分支不会编进来。

### 两个执行环境变量

ONNX 会话的执行设备与线程数由两个环境变量决定，都读自 `inference/model_session.cpp`：

| 变量 | 取值 | 缺省 | 作用 |
|---|---|---|---|
| `AUTONOMY_PERCEPTION_ONNX_EP` | `cpu` 或 `cuda` | `cpu` | 执行设备；写别的值直接报错返回空会话 |
| `AUTONOMY_PERCEPTION_ONNX_THREADS` | 1–256 | `cuda` 时 1，`cpu` 时 4 | 每会话的 `intra_op_num_threads` |

缺省是 **CPU**，不是 CUDA：机器上有 GPU 但没设这个变量时，八个头会全部跑在 CPU 上，现象是「能出结果
但慢得离谱」。线程数缺省按设备分开，是因为 RGB 管线会同时加载多个会话——每个都吃 ORT 的默认线程池
会互相抢核。

```bash
export AUTONOMY_PERCEPTION_ONNX_EP=cuda
export AUTONOMY_PERCEPTION_ONNX_THREADS=1
```

## 参数

参数定义在 `perception/yolo_detector/proto/perception.proto`，默认值取自
`conf/yolo_detector.pb.txt` 的 `engine` 段。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `backend` | enum，`BACKEND_ONNX` | 推理后端 | 选 TensorRT 但无匹配 GPU 时加载失败 |
| `input_width` / `input_height` | int，640 / 640 | 模型输入尺寸 | 与模型文件不符时推理报形状错误 |
| `confidence_threshold` | double，0.25 | 置信度下限 | 提高后漏检增多；降低后误检增多 |
| `nms_iou_threshold` | double，0.7 | NMS 的 IoU 阈值 | 过高保留重复框；过低合并掉相邻目标 |
| `max_detections` | int，100 | 单帧最多保留的框数 | 过小在人群场景被截断 |
| `camera_frame` | string，`camera_color_optical_frame` | 相机坐标系 | 与 TF 不一致时投影全部偏移 |
| `models[].class_names_file` | string | 类别名文件 | 与模型训练标签不一致时类别全错 |
| `tasks[].enable` | bool | 是否启用该头 | 关闭后对应输出通道不再发布 |

## 使用指南

启动前把工作目录设为 ONNX 资产根，因为配置里的模型路径是相对路径：

```bash
export AUTOLINK_LIB_PATH=<install>/lib
export AUTOLINK_CONF_PATH=<perception>
<mainboard> -d <perception>/dag/yolo_detector.dag --disable_plugin_autoload
```

裁剪任务头不需要改代码，改配置即可：

```text
# autonomy/perception/yolo_detector/conf/yolo_detector.pb.txt
tasks {
  kind: TASK_DETECT
  enable: true
  model_id: "detect"
  topic: "/perception/onnx/detect"
}
tasks {
  kind: TASK_SEGMENT
  enable: false
  model_id: "segment"
  topic: "/perception/onnx/instance"
}
```

确认输出是否正常：

```bash
autolink channel info /perception/onnx/detect
autolink channel hz /perception/onnx/track
```

换后端时要做一致性对比：同一张图分别用 ONNX、CPU、TensorRT 各跑一次，比较框与分数。
差异超过 1% 说明转换参数或精度设置有问题，常见原因是 FP16 与校准表不匹配。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 无任何输出 | 无图像输入或任务头未启用 | 用 `channel hz` 查输入通道，检查 `tasks[].enable` |
| 类别全错 | 通道顺序为 BGR，或标签文件不匹配 | 确认输入为 RGB，核对 `class_names_file` |
| 框整体偏移 | 预处理与还原用的缩放参数不一致 | 两侧共用同一个 `s` 与 `p` |
| 密集场景漏检 | `max_detections` 过小 | 提高到 300 |
| 重复框 | `nms_iou_threshold` 过高 | 降到 0.5 |
| 换后端结果不同 | 精度或转换参数不同 | 关闭 FP16 重建引擎，再对比 |
| 跟踪与检测框不一致 | 未满足复用条件 | 检查引擎、输出名、输入尺寸三项 |
| 语义通道推理变慢 | 官方 opset 20 图的三处 Resize 落在 CPU | 换 `*-sem-opset18.onnx` |
| 有 GPU 但推理很慢 | 缺省 EP 是 `cpu`，没设环境变量 | 导出 `AUTONOMY_PERCEPTION_ONNX_EP=cuda` |
| 多任务并发时互相拖慢 | 每个会话各占一套 ORT 线程池 | 设 `AUTONOMY_PERCEPTION_ONNX_THREADS` |
| 标签整体错位 | 类别文件与图的类别空间不一致 | 按任务换对应的 `labels/*.txt` |
| 深度当距离用，薄物穿透 | 它是预测深度，不是实测 | 需要真实距离时用实测深度或激光 |
| 回放时 id 频繁跳变 | 输入间隔超过 0.5 s | 属预期；连续流不跳才正常 |

## 小结

检测链路四段中有三段是工程代码：预处理决定框偏不偏，解码决定类别对不对，后处理决定漏检与
重复。YOLO26 的八个任务头共享预处理但各自独立推理，跟踪头在条件满足时可以省掉一次前向。
阈值必须在目标场景上重新标定，不能沿用默认值。

## 延伸阅读

- 感知总体架构：[感知架构](05_architecture.md)
- 数学基础与坐标变换：[感知数学](03_math.md)
- 深度与特征提取：[DeFM 深度特征](14_defm_depth_features.md)
- 结果如何进入避障：[障碍感知](08_obstacle_perception.md)
