# SegFormer / YOLO26 ONNX 部署

这个配置复用 `autonomy::perception::base::Component`，不修改默认 MoGe / 人员跟踪配置。运行部分用 C++、ONNX Runtime 和 AutoLink，不需要 Python 或 ROS 节点。`autoviz` 直接订阅可选的标准 `automsgs.msgs.sensor_msgs.Image` (`bgr8`) 预览；原始结果仍在各自的通道发布。

## 任务与部署资产

- YOLO26n：检测、实例分割、分类、姿态、旋转框、Cityscapes 语义分割、单目深度。使用 [Ultralytics v8.4.0 ONNX 资产](https://github.com/ultralytics/assets/releases/tag/v8.4.0)，源图和兼容图的名称与哈希见安装目录的 `models/yolo/yolo26.sha256`。跟踪复用检测模型和 C++ 关联器，不需要第八个 YOLO26 图；现有关联器在相邻输入时间戳间隔超过 0.5 s 时会分配新 ID。
- SegFormer-B0：使用 [NVIDIA ADE20K checkpoint](https://huggingface.co/nvidia/segformer-b0-finetuned-ade-512-512/tree/489d5cd81a0b59fab9b7ea758d3548ebe99677da)，固定 NCHW `1×3×512×512`、FP32、ONNX opset 17，输入 `pixel_values`，输出 `logits`。在线按 ImageNet 参数归一化；将 logits 双线性插值至原图大小后取类别 ID。
- 原始输入为 `sensor_msgs.Image` (`rgb8` 或 `bgr8`)。检测类输出为 `vision_msgs.Detection2DArray`，分类为 `vision_msgs.Classification`，两路语义为 `mono8` 类别 ID，深度为对齐原图的 `32FC1`（模型预测米制深度，不是实测距离）。预览为 `<原始结果通道>/preview`。语义 ID 分别对应模型的 Cityscapes 训练 ID 和 ADE20K 的 `id2label`，不是两表之间的互换 ID。若需要独立二值实例掩码或姿态关键点，可使用既有的 `instance_masks_topic` 和 `keypoints_topic` 配置；相机部署默认不启用这两个附加通道。
- 使用官方端到端 YOLO26 导出。实例分割支持 `output0=[1,N,38]`、`output1=[1,32,160,160]` 的 mask 系数/原型组合，也保留旧的框+独立概率掩码模式。旋转框默认采用 `[cx,cy,w,h,conf,cls,angle]`、角为弧度；旧模型可单独启用 `obb_angle_first`。分类和旋转框的类别表与 COCO 检测类别表不同，应通过 `models[].class_names_file` 或 `class_names` 分别设置。

在 SpaceHero 中，已部署资产保存在 `/workspace/autonomy/data/perception_onnx`。查找模型时以进程工作目录为准；运行下面命令前切换到资产根目录。目录中应有 `models/` 和 `labels/`。准备好全部资产（包括下面的语义兼容图）后，在 `models/` 下运行 `sha256sum -c <感知目录>/models/yolo/yolo26.sha256` 验证；类别文件按照 ONNX `names` 元数据的连续索引顺序，每行一个名称，不含索引和空行。预设使用 `yolo26n.txt`（检测、实例分割、跟踪共享）和单独的 `yolo26n-cls.txt`、`yolo26n-obb.txt`、`yolo26n-pose.txt`。

YOLO26 语义预设加载 `models/yolo26n-sem-opset18.onnx`。对当前锁定的官方 opset 20 文件，旧配置在 ORT 1.23.2 CUDA 中会把三处 `Resize` 分配给 CPU；兼容图仅把该特定图的默认 opset 声明改为 18，不改节点、权重、输入分辨率或输出协议。保留官方原图，此操作仅适用于哈希匹配的那一版，不可用来通用降级其他 ONNX。迁移时可直接复制带校验和的兼容图，或安装 `onnx==1.17.0` 后离线生成一次：

```bash
python3 <感知目录>/models/yolo/prepare_semantic_opset18.py \
  models/yolo26n-sem.onnx models/yolo26n-sem-opset18.onnx
```

从源码树或安装目录均可运行上述准备脚本，不是部署运行依赖。需要继续使用原图时，在配置副本里把 `cityscapes` 模型的路径改回 `models/yolo26n-sem.onnx`。

SegFormer 的一次性离线导出可以使用 PyTorch/Transformers（这不是运行依赖）。从上面的固定 revision 下载 `config.json`、`model.safetensors` 和 `preprocessor_config.json` 到 `models/segformer-checkpoint/`，在资产根目录导出：

```python
import torch
from transformers import SegformerForSemanticSegmentation

model = SegformerForSemanticSegmentation.from_pretrained(
    "models/segformer-checkpoint", local_files_only=True
).eval()
with torch.no_grad():
    torch.onnx.export(model, (torch.zeros(1, 3, 512, 512),),
                      "models/segformer-b0-ade20k.onnx", opset_version=17,
                      input_names=["pixel_values"], output_names=["logits"],
                      dynamo=False)
```

## 源码布局

- `engine/`：AutoLink 组件、任务调度和纯 C++ 图像回放入口。
- `inference/` 与 `models/`：模型会话、图像预处理和导出图适配。
- `tasks/`：各任务解码；`conf/`：ONNX 和 Autoviz 配置；`dag/`、`launch/`：启动描述。
- 权重、样例和验收数据留在工作空间 `data/perception_onnx/`，不放进源码树。

## 编译和运行

在 `SpaceHero` 的 `/workspace/autonomy` 中，启用 `AUTONOMY_BUILD_PERCEPTION`、`BUILD_ONNXRUNTIME` 和 `BUILD_AUTOVIZ`。ONNX Runtime SDK 须能被 CMake 找到（例如传入 `-DOnnxRuntime_ROOT=<SDK>`）。

```bash
source /opt/ros/humble/setup.bash  # 当前容器的 colcon 构建环境
colcon build --packages-up-to autonomy --cmake-args \
  -DBUILD_ONNXRUNTIME=ON -DBUILD_AUTOVIZ=ON -DBUILD_TEST=ON
build/autonomy/bin/autonomy.perception.base.component_test
```

终端 A 启动相机订阅。默认输入 `/camera/color/image_raw`；需要时复制 DAG 后修改两个组件的 `readers.channel`：

```bash
prefix=/workspace/autonomy/install/autonomy
perception="$prefix/share/autonomy/perception"
export AUTOLINK_LIB_PATH="$prefix/lib"
export AUTOLINK_CONF_PATH="$perception"
cd /workspace/autonomy/data/perception_onnx
"$prefix/bin/mainboard" -d "$perception/dag/onnx_camera.dag" --disable_plugin_autoload
```

也可以通过 `autolink launch` 启动：在同一个资产目录运行以下命令，并保留以上环境变量。

```bash
export PATH="$prefix/bin:$PATH"
export AUTOLINK_DAG_PATH="$perception"
"$prefix/bin/autolink" launch start "$perception/launch/onnx_camera.launch"
```

### CPU 与 CUDA

默认使用 CPU Execution Provider，每模型 4 个 intra-op 线程，任务串行。可在启动 `mainboard` / `autolink launch` 之前设置 `AUTONOMY_PERCEPTION_ONNX_THREADS`（每个会话的 intra-op 线程数）来按机器调优。

SpaceHero 的 RTX 4090 D 可使用独立放置的 ONNX Runtime 1.23.2 CUDA 库，避免替换共享安装中的 CPU Runtime。确认目录含 `libonnxruntime.so.1`、`libonnxruntime_providers_shared.so`、`libonnxruntime_providers_cuda.so`；以下变量只需加到推理进程的启动环境：

```bash
export AUTONOMY_PERCEPTION_ONNX_EP=cuda
# 可选：AUTONOMY_PERCEPTION_ONNX_WORKERS=3（CUDA 默认；1 为串行）
ort_cuda=/workspace/autonomy/.deps/onnxruntime-gpu-1.23.2/lib
cudnn=/opt/venv/lib/python3.10/site-packages/nvidia/cudnn/lib
export LD_LIBRARY_PATH="$ort_cuda:/usr/local/cuda/lib64:$cudnn${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

CUDA 默认用 3 个持久线程并行独立的 ONNX 任务；同一帧的结果仍一并发布，跟踪继续复用本帧检测，不会重复推理。运行在 C++ 中；`cudnn` 路径仅用于加载现有原生共享库，不会启动 Python。也可以替换成系统 cuDNN 9 路径。显式请求 CUDA 但 Provider 无法加载会在模型初始化时报错，不静默切回整图 CPU。设回 `AUTONOMY_PERCEPTION_ONNX_EP=cpu` 并不添加上述 GPU 库路径，即可恢复 CPU 模式。

### 可视化与回放

终端 B 在有图形环境的容器中打开九宫格预设：

```bash
prefix=/workspace/autonomy/install/autonomy
"$prefix/bin/autoviz" --no-ws -c \
  "$prefix/share/autonomy/perception/conf/onnx_perception.autoviz"
```

无相机时，可从终端 C 回放同尺寸的连续图像消息（工具需以 `BUILD_TOOLS=ON` 构建）：

```bash
cd /workspace/autonomy/data/perception_onnx
/workspace/autonomy/install/autonomy/bin/autonomy.perception_image_replay \
  --hz 30 --sample /camera/color/image_raw=inputs/bus.jpg
```

回放以 `--hz` 限制输入帧率，Autoviz 显示的是接收到的预览帧率，不是 GPU 内核速度。队列深度为 1；过载时跳过过期帧。

单张图像不一定为每项任务提供合适的目标。SpaceHero 的 `validation-bundle/` 另有按任务选用公交车、人物、狗和航拍船只的回放配置，能同时检查九路预览。实例分割应查看掩码区域而不只是框；深度预览以当前帧 p5–p95 拉伸显示，不能用于固定距离量测。本文的模型大小和预处理对应上述固定导出，不保证其他导出选项（例如非端到端检测头、动态 batch、量化）的兼容性。
