# 快速开始

目标：让一条感知链路跑起来，并确认输出可被下游读取。感知有两个检测档位（默认档与八项全开）和一条
独立的深度细化链，三者各自一套 launch、dag 与配置，选错了会看到完全不同的通道名。

![两个检测档位与深度细化链的输入输出](images/fig_perception_quickstart.png)

先看左右两块：通道名、任务数、模型格式三处一一对应，选档位就是选这三样。下面一块是深度：它吃
**两路**输入，缺一路不处理——这一点最容易和「单目深度估计」混起来。

## 前置条件

| 条件 | 说明 |
|---|---|
| 构建产物 | `/workspace/autonomy/build/autonomy/bin` 下有 `autolink`，`lib` 下有 `libperception_onboard.so` |
| 模型文件 | 不随仓库分发。`models/` 目录里只有注册与解析代码，配置写的是相对路径 |
| 相机数据 | 检测读 `/camera/color/image_raw`，深度读自己前缀下的两路 |
| 环境变量 | `AUTOLINK_CONF_PATH` 必须指向组件目录，相对模型路径按它解析 |

第三行的两个通道名不同：检测用 `color`，深度用 `depth_estimation` 前缀。换相机或换驱动时，两边要一起改。

## 两个检测档位

| 项 | `perception.launch` | `yolo_detector.launch` |
|---|---|---|
| dag | `perception/yolo_detector/dag/perception.dag` | `.../dag/yolo_detector.dag` |
| 配置 | `conf/perception.pb.txt` | `conf/yolo_detector.pb.txt` |
| 任务 | `DETECT`、`TRACK` | 八项全开 |
| 类别 | 只暴露 `person` | 按各模型的标签文件 |
| 模型格式 | `yolo26n-detect.engine`（TensorRT） | 7 个 `.onnx` |
| 输出前缀 | `/perception/base/` | `/perception/onnx/` |
| 会话数 | 1（检测与跟踪共用） | 每任务一个 |

默认档只关心人：跟随、避让这两类业务够用，算力占用也最小。八项全开适合做数据采集与离线评测，
在边缘设备上开齐通常跑不到实时。两者可以同时起——话题前缀不同，不会互相覆盖。

## 步骤

`perception.launch` 与 `yolo_detector.launch` 的 dag 路径是 `perception/yolo_detector/dag/…`，深度那条是
`dag/depth_estimator.dag`——两者的解析根不同。三个 `*_PATH` 变量都按冒号分号列表逐项查找，把两个根
都放进去就能一次配好：

```bash
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/perception/yolo_detector/launch:$PWD/autonomy/perception/depth_estimation/launch:$AUTOLINK_LAUNCH_PATH
export AUTOLINK_DAG_PATH=$PWD/autonomy:$PWD/autonomy/perception/depth_estimation:$AUTOLINK_DAG_PATH
export AUTOLINK_CONF_PATH=$PWD/autonomy/perception/yolo_detector:$PWD/autonomy/perception/depth_estimation:$AUTOLINK_CONF_PATH
export AUTOLINK_LIB_PATH=/workspace/autonomy/build/autonomy/lib:$AUTOLINK_LIB_PATH
```

只起检测时前三条里的深度目录可以省，但 `AUTOLINK_DAG_PATH` 少了 `perception/depth_estimation`，
`depth_estimator.launch` 会在启动阶段报找不到 dag。

然后起默认档：

```bash
autolink launch start perception.launch
autolink launch list
```

换成八项全开只改 launch 名：`autolink launch start yolo_detector.launch`。两条 dag 都从 `$PWD/autonomy`
起算，因此 `cd` 到 `src/autonomy` 这一步不能省。

## 期望输出

| 档位 | 通道 | 判据 |
|---|---|---|
| 默认 | `/perception/base/detections` | 频率跟相机，框只出 `person` |
| 默认 | `/perception/base/tracks` | 相同 id 跨帧延续 |
| 全开 | `/perception/onnx/detect`（及各任务同名通道） | 八个通道都有频率 |
| 全开 | `/perception/onnx/*/preview` | 与检测同频的预览图 |

```bash
autolink channel hz /perception/base/detections
autolink channel hz /perception/onnx/detect
```

频率为零说明没有图像进来，而不是推理失败；频率明显低于相机帧率说明推理跟不上。这两种情况的
处理方向完全不同，先看频率再翻日志。

## 深度细化

```bash
autolink launch start depth_estimator.launch
```

它与检测**不是**同一件事：输入是 RGB 加一路原始深度，输出是细化后的深度。两路都到才处理，`Proc`
进来先判空；原始深度尺寸与 RGB 不一致时按最近邻缩放到 RGB 尺寸再送模型。

| 项 | 值 |
|---|---|
| 输入 | `/perception/depth_estimation/rgb`、`/perception/depth_estimation/raw_depth` |
| 模型 | `lingbot_depth_vitl14_640x480_t1610.onnx` |
| 画布与 token | 640×480、1610 |
| 输出 | `/depth`、`/mask`、`/preview`、`/frame`，同前缀 |
| `frame_id` | 缺省 `camera` |

## 参数

两份配置分属两个组件，参数不互通。混在一张表里读，很容易把深度的键填到检测块里。

### 检测引擎

位置：`perception/yolo_detector/conf/yolo_detector.pb.txt` 的 `engine` 与 `models[]`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `engine.backend` | 枚举，`BACKEND_ONNX` | 推理后端 | 改成 TensorRT 需要对应引擎文件 |
| `engine.input_width` / `input_height` | uint32，640×640 | letterbox 目标 | 与模型导出尺寸不一致会报形状错误 |
| `engine.confidence_threshold` | float，0.25 | 置信度门限 | 调高漏检、调低误检 |
| `engine.nms_iou_threshold` | float，0.7 | NMS 的 IoU 门限 | 偏高保留重复框 |
| `engine.max_detections` | uint32，100 | 单帧框数上限 | 密集场景截断 |
| `engine.camera_frame` | string，`camera_color_optical_frame` | 结果坐标系 | 与 TF 不一致时投影失败 |
| `models[].input_width` / `input_height` | uint32，各任务不同 | 该任务自己的输入尺寸 | 改错单个任务会只坏它一个通道 |

### 深度估计

位置：`perception/depth_estimation/conf/depth_estimator.pb.txt`。它自有 proto，与检测引擎没有共用字段。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `execution_provider` | string，`cuda` | 深度执行的设备 | 无 GPU 时改 `cpu`，否则初始化失败 |
| `depth_scale` | float，1000.0 | 16 位毫米转米 | 传感器已给米时填 1000 会小一千倍 |
| `min_depth` / `max_depth` | float，0.1 / 6.0 | 有效范围与预览色带上限 | 只影响有效性与配色，不改模型输出 |
| `mask_threshold` | float，0.5 | 有效掩码的判定阈值 | 调高掩码收缩，调低混入噪声 |
| `publish_mask` / `publish_preview` | bool，true | 是否发掩码与预览 | 关掉后对应通道不存在 |

`depth_scale` 是深度链上最常错的一项：原始传感器给毫米用 1000，给米用 1。错了整张图差三个数量级，
而预览图看起来仍然「有形状」，很容易被当成模型问题。

## 接入导航

感知输出要进入规划，必须经过障碍层：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["深度或激光"] --> B["障碍层"]
  B --> C["代价地图"]
  C --> D["规划"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,D process
  class C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

在感知里直接「加障碍」是错的：膨胀、清除与失效都发生在代价地图层，跳过它会让障碍要么不膨胀、
要么永远擦不掉。具体接口见[障碍感知](08_obstacle_perception.md)。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `autolink launch start` 报找不到 launch | `AUTOLINK_LAUNCH_PATH` 未设或路径错 | 按上面五条导出 |
| 进程起来即退出，日志报配置找不到 | `AUTOLINK_CONF_PATH` 未指向组件目录 | 指向 `perception/yolo_detector` |
| 报模型不存在 | 相对模型路径没按 `AUTOLINK_CONF_PATH` 落到实际文件 | 核模型放置位置 |
| 无检测输出 | 没有图像进来 | 查 `/camera/color/image_raw` 的频率 |
| 输出频率远低于帧率 | 推理慢或八项全开 | 降输入尺寸，或换回默认档 |
| 深度通道只有一条 | 只起了检测，没起 `depth_estimator.launch` | 两条链各自独立 |
| 深度链无输出且无报错 | 原始深度没进来 | 查 `/perception/depth_estimation/raw_depth` |
| 深度值整体偏小 | `depth_scale` 与传感器量纲不符 | 毫米 1000、米 1 |
| 框位置偏移 | 预处理与还原参数不一致 | 见[传感器管线](06_sensor_pipeline.md) |
| CUDA 报错 | 无 GPU 或驱动不匹配 | 先改 `cpu` 验证链路 |

## 小结

快速开始只有三件事要确认：选了哪个档位（决定通道前缀与任务数）、环境变量是否五条齐全、深度的
`depth_scale` 是否与传感器量纲一致。验证只看两个数：通道有频率、内容符合物理直觉。

## 延伸阅读

- 参数与任务头细节：[使用指南](04_usage.md)
- 预处理与坐标系：[传感器管线](06_sensor_pipeline.md)
- 推理与后处理：[视觉检测](07_vision_detection.md)
- 障碍如何进地图：[障碍感知](08_obstacle_perception.md)

接下来读：[数学原理](03_math.md)。
