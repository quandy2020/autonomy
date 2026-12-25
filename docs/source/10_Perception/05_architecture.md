# 感知架构

感知按「组件」组织：每个组件是一个独立进程或图，内部有自己的预处理、推理与后处理。
本页说明组件的通用结构、调度方式、两份 DAG 的差别，以及 ONNX 与 TensorRT 两条后端路径。

![一个组件、一条队列、一个协程任务](images/fig_perception_component.png)

上面一排是数据必经的五个位置：通道、读队列、调度任务、管线、写出。下面两张卡片是仓库里
实际存在的两份 DAG——它们注册同一个组件类，差别在配置文件与 launch 策略。

## 组件通用结构

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  CH["通道"] --> RD["Reader（qos depth）"]
  RD --> DV["DataVisitor"]
  DV --> CO["协程任务"]
  CO --> P0["Proc()"]
  P0 --> P1["预处理"]
  P1 --> P2["推理"]
  P2 --> P3["后处理"]
  P3 --> WR["Writer：每个启用的 task 一条"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class RD,DV,CO,P0,P1,P2,P3,WR process
  class CH data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

五个位置顺序固定。`Proc()` 是唯一入口，签名是 `bool Proc(const std::shared_ptr<Image>&)`；
预处理器、推理会话、后处理器都在 `Pipeline` 里，组件本身只负责把输入接进来、把输出写出去。

## 调度：一条读队列，一个协程任务

组件不创建自己的推理线程池。`autolink::Component<M0>::Initialize()` 做三件事：按 DAG 里的
`readers[0]` 建 Reader（`qos_profile` 原样拷进 `ReaderConfig`），建 `DataVisitor`，再用
`scheduler->CreateTask` 把回调注册成一个协程任务。真实模式下 `Proc()` 在调度器的协程里执行；
仿真模式下改成直接回调。

| 事实 | 位置 | 后果 |
|---|---|---|
| 只读一个通道 | `Component<M0>` 的 `Initialize()` | 多传感器要拆多个组件或在组件内自行订阅 |
| `qos_profile.depth = 1` | `dag/perception.dag` | 处理慢时中间帧不排队，只拿最新的 |
| 一个协程任务 | `scheduler->CreateTask` | 同一组件内 `Proc()` 不会并发进入 |
| 线程在运行时里 | `intra_op_num_threads` | 计算并行度由 ONNX 会话决定，不是组件 |

第二条最容易被忽略：队列深度 1 意味着「宁可丢帧，不积压」。下游看到的帧率下降，但延迟不会
随时间增长。需要补帧时应该降分辨率或降任务数，而不是把队列调深——调深只会把延迟换成堆积。

## 两份 DAG

| DAG | 组件与配置 | 启用的任务 | 输出通道 | launch 策略 |
|---|---|---|---|---|
| `perception.dag` | `YoloDetectorComponent` + `conf/perception.pb.txt` | `TASK_DETECT`、`TASK_TRACK` | `/perception/base/detections`、`/perception/base/tracks` | `exception_handler=respawn`，`respawn_limit=3` |
| `yolo_detector.dag` | 同一个组件 + `conf/yolo_detector.pb.txt` | 八个任务全开 | `/perception/onnx/*` 八条 | 未声明 `exception_handler` |

默认栈用第一份：接相机原图，只跑检测与跟踪，异常退出后由 launch 拉起（`respawn_limit=3`）。第二份是完整任务面，
调试时用；进程退出后不会被拉起。两份 DAG 的 `readers` 都指向 `/camera/color/image_raw`。

## 执行后端

配置里的 `backend` 只有两个合法值，校验在 `engine/options.cpp`：

| 后端 | 实现位置 | 输入 | 默认执行设备 |
|---|---|---|---|
| `BACKEND_ONNX` | `common/network/backend/onnx` | `.onnx` | `cpu`，可用环境变量切 `cuda` |
| `BACKEND_TENSORRT` | `common/network/backend/tensorrt` | TensorRT 引擎文件 | GPU |

ONNX 路径的执行设备不写在配置文件里，由环境变量控制：

| 变量 | 取值 | 默认 | 作用 |
|---|---|---|---|
| `AUTONOMY_PERCEPTION_ONNX_EP` | `cpu` / `cuda` | `cpu` | 选择 ONNX Runtime 执行提供者，其他值直接报错 |
| `AUTONOMY_PERCEPTION_ONNX_THREADS` | 1–256 | `cuda` 时 1，否则 4 | 单个会话的 `intra_op_num_threads` |

默认线程数是刻意的：一个组件里有多个会话（七个模型服务八个任务），如果每个都吃机器默认线程数，
线程会成倍膨胀。`cuda` 下把 CPU 线程压到 1，是因为计算已经在 GPU 上。

## 数据流

输入只有一条通道：`/camera/color/image_raw`（`sensor_msgs::Image`），由 DAG 的 `readers[0]` 指定；
八个任务读同一帧。输出按任务分开：

| 任务 | topic | 输入尺寸 | 备注 |
|---|---|---|---|
| `TASK_DETECT` | `/perception/onnx/detect` | 640×640 | 带 `preview_topic` |
| `TASK_SEGMENT` | `/perception/onnx/instance` | 640×640 | 实例掩码 |
| `TASK_POSE` | `/perception/onnx/pose` | 640×640 | 关键点 |
| `TASK_CLASSIFY` | `/perception/onnx/classify` | 224×224 | 单标签 |
| `TASK_OBB` | `/perception/onnx/obb` | 1024×1024 | 旋转框 |
| `TASK_TRACK` | `/perception/onnx/track` | 640×640 | 复用 detect 模型 |
| `TASK_SEMANTIC` | `/perception/onnx/semantic` | 1024×1024 | 类别图 |
| `TASK_DEPTH` | `/perception/onnx/depth` | 768×768 | 米制深度 |

预览通道是把结果画回图上的 BGR 图，给人看的；功能链路上游只订阅结果通道。关掉预览不影响
检测与跟踪，只影响 autoviz 上的观感。

## 资源与调度

| 资源 | 约束 | 现象 |
|---|---|---|
| CPU | ONNX 默认 4 线程 | 单核打满时相机回调被拖慢，帧率下降而延迟平稳 |
| GPU | 七个模型各建一个会话 | 显存不足时建会话失败，组件初始化失败 |
| 内存 | 每帧 letterbox 后的画布 | 大分辨率输入按面积增长 |

## 源码地图

| 想看 | 路径 |
|---|---|
| 组件与入口 | `autonomy/perception/yolo_detector/engine/` |
| 会话与张量 | `autonomy/perception/yolo_detector/inference/` |
| 两份 DAG | `autonomy/perception/yolo_detector/dag/` |
| 两份 launch | `autonomy/perception/yolo_detector/launch/` |
| 深度估计 | `autonomy/perception/depth_estimation/` |
| 激光三维检测 | `autonomy/perception/center_point_detector/`（见[激光 3D 检测](16_lidar_centerpoint.md)） |
| 跟踪 | `autonomy/perception/minicpm_tracker/`、`uast_tracker/`（见[目标跟踪](17_tracking.md)） |

## 失效条件

| 条件 | 后果 |
|---|---|
| 队列深度调到 >1 | 延迟随负载增长，看起来像「越跑越慢」 |
| `AUTONOMY_PERCEPTION_ONNX_EP=cuda` 但机器无 CUDA | 建会话失败，组件 `Init()` 返回 false |
| 八个任务全开且显存不足 | 后建的会话失败，前几个仍能跑 |
| 用 `yolo_detector.launch` 跑长时任务 | 崩溃后无人拉起 |

四条都不会给出「感知不准」这类提示，只会表现为启动失败或帧率下降。

## 小结

感知组件是「一条队列 + 一个协程任务 + 一条管线 + 若干 Writer」。部署看 DAG，性能看后端与
线程数，稳定性看 launch 的 respawn 策略。队列深度与线程数是两个最常被调错的参数。

## 延伸阅读

- 传感器接入：[传感器管线](06_sensor_pipeline.md)
- 推理细节：[视觉检测](07_vision_detection.md)
- 深度到障碍：[障碍感知](08_obstacle_perception.md)
