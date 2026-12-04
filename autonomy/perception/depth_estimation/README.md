# depth_estimation

LingBot-Depth RGB-D 深度融合的 C++ / ONNX Runtime / AutoLink 部署。

- 上游算法：<https://github.com/robbyant/lingbot-depth>（Apache-2.0，ECCV 2026）
- 权重：`robbyant/lingbot-depth-pretrain-vitl-14-v0.5`（`model.pt`，1.28 GB）
- 作用：把稀疏 / 带噪的原始深度图和 RGB 一起送进 DINOv2-RGBD 编码器，
  输出稠密、保持真实尺度的深度图和置信 mask，供建图、避障、抓取使用

## 与上游的对应关系

| 上游（Python） | 本实现（C++） |
| --- | --- |
| `mdm/model/v2.py` `MDMModel.forward` | 导出进 ONNX 图，`depth_estimator.cpp` 编排 |
| `modules_rgbd_encoder.py`（token 化 + ViT + 深度 log remap） | 同上，图内 |
| `modules_decoder.py`（ConvStack + depth/mask head） | 同上，图内 |
| `prepare_tokens_with_masks` 的深度 token 丢弃 | 等价的注意力 key mask（见「导出」） |
| `example.py` 预处理 / 伪彩色 | `depth_preprocess.cpp`、`depth_postprocess.cpp` |
| `mdm/utils/geo.py` `depth_to_pointcloud` | 未移植（下游按内参自行转点云） |
| Python 脚本推理 | `depth_estimator_component.cpp`（AutoLink 组件） |

## 模型

导出的图是整网单文件，输入输出固定：

```
image      float32 (1, 3, 480, 640)   RGB, [0,1]
depth      float32 (1, 480, 640)      米, 0/inf/nan 表示无效
depth_out  float32 (1, 1, 480, 640)   细化后的深度，米
mask_out   float32 (1, 1, 480, 640)   置信度，> 0.5 保留
```

- 网络画布固定 640x480，宽高比在导出时固化；C++ 侧按比例 letterbox，
  推理后裁回原分辨率（`depth_preprocess.cpp`）
- 默认 token 预算 1610（35x46 patch），对应上游 `resolution_level≈1.5`；
  质量档 3588（52x69，`resolution_level=9`），见「实测」的速度/精度取舍
- 深度输入取对数域（`remap_depth_in='log'`），输出 `exp` 回米制，都在图内
- `onnx_compatible_mode=True` 导出：关掉 antialias 插值和位置编码的
  data-dependent 分支，保证 trace 与 PyTorch 数值一致

## 导出 ONNX（一次性）

上游推理默认走 xFormers 的**变长注意力**：没有有效测量的深度 patch 会被
直接丢弃，序列长度逐帧变化，无法直接 trace 成静态图。本实现把它换成
**等价的加性 key mask**（无效深度 token 的 key 置 `-inf`，图像 / cls
token 的注意力权重因此完全相同），序列长度固定，可导出、可跨帧复用。

`scripts/lb_depth_runtime.py` 里同时提供两条路径：

- `install_xformers_cpu_shim()`：用逐段 SDPA 实现 xFormers 用到的两个接口，
  让上游「丢 token」的代码在无 GPU / 无 xformers 的机器上也能跑，作为参考
- `patch_attention_with_mask()` + `build_token_mask()`：导出用的 mask 路径

导出脚本会先跑这两条路径并逐像素比对，再写 ONNX、再用 ORT 复核：

```bash
cd /workspace/autonomy/.deps/lingbot            # 参考实现与权重目录
python3 -m venv venv
venv/bin/pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cpu
venv/bin/pip install numpy pillow huggingface_hub onnx onnxruntime opencv-python-headless

# 权重：ModelScope 镜像比 HF 快很多
curl -C - -L -o models/model.pt \
  https://www.modelscope.cn/models/Robbyant/lingbot-depth-pretrain-vitl-14-v0.5/resolve/master/model.pt

M=<repo>/autonomy/perception/depth_estimation
PYTHONPATH=$M/scripts:/workspace/autonomy/.deps/lingbot/src2 \
  venv/bin/python $M/scripts/export_onnx.py \
    --checkpoint models/model.pt \
    --out $M/models/lingbot_depth_vitl14_640x480_t1610.onnx
```

实测输出（见「实测」表）：mask 路径与上游丢 token 路径 **逐位相同**，
ONNX 与 PyTorch 的差异在 0.1 mm 量级。

模型 1.28 GB，不随源码提交；CMake 用 `install(... OPTIONAL)` 安装，
没导出时构建不会失败，只是运行时缺文件。

## 组件接口

Reader：

- `/perception/depth_estimation/rgb`（`sensor_msgs/Image`，`bgr8` / `rgb8`）
- `/perception/depth_estimation/raw_depth`（`16UC1` 毫米，按 `depth_scale`
  换算；或 `32FC1` 米）

Writer：

- `/perception/depth_estimation/depth`（`32FC1`，米，mask 外为 0）
- `/perception/depth_estimation/mask`（`mono8`，0/255）
- `/perception/depth_estimation/preview`（`bgr8`，RGB | 原始深度 | 细化深度）
- `/perception/depth_estimation/frame`（`DepthEstimationFrame`：分段耗时、
  稀疏率、细化后有效率、深度范围）

两路 reader 由 DAG 配置，`Component<Image, Image>` 的第一个 reader 是 RGB、
第二个是原始深度，顺序不能反。

## 构建

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy \
  --cmake-args -DOnnxRuntime_ROOT=/workspace/autonomy/.deps/onnxruntime-gpu-cpp
```

## 验证

一条命令跑完全部检查（安装后，在 `share/autonomy/perception` 下执行）：

```bash
./depth_estimation/scripts/verify.sh
```

等价的手工步骤：

```bash
cd /workspace/autonomy/install/autonomy/share/autonomy/perception
export LD_LIBRARY_PATH=/workspace/autonomy/.deps/onnxruntime-gpu-cpp/lib:/workspace/autonomy/install/autonomy/lib:$LD_LIBRARY_PATH
/workspace/autonomy/build/autonomy/bin/autonomy.perception.depth_estimator_test

/workspace/autonomy/build/autonomy/bin/autonomy.perception_depth_replay \
  --rgb depth_estimation/testdata/rgb.png \
  --depth depth_estimation/testdata/raw_depth.png \
  --model depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx \
  --out /tmp/depth_refined.png --preview /tmp/depth_comparison.png

/workspace/autonomy/build/autonomy/bin/autonomy.perception_depth_stub \
  depth_estimation/testdata

# mainboard + DAG 链路
GLOG_logtostderr=1 /workspace/autonomy/install/autonomy/bin/mainboard \
  -d dag/depth_estimator.dag &
/workspace/autonomy/build/autonomy/bin/autonomy.perception_depth_stub \
  depth_estimation/testdata --publish-only
```

> fixture、模型与 conf 都按当前目录解析，必须在 `share/autonomy/perception`
> 下运行；在 build 目录直接跑会因找不到 testdata 而 skip，却仍显示 PASSED。

单测覆盖：

- `DepthEstimatorConfig.RejectsInvalidSettings`：非法配置在 `Init()` 前报错
- `DepthEstimatorPreprocess.LetterboxMatchesPython`：缩放/偏移与
  `make_fixture.py` 一致
- `DepthEstimatorPreprocess.PreprocessMatchesFixture`：RGB 张量与 Python 对齐
- `DepthFixtureTest.OnnxMatchesTorch`：ONNX Runtime 与 PyTorch 参考逐像素
  对比（mean / p99 / max）
- `DepthEstimatorPostprocess.*`：恢复分辨率、mask 阈值
- `DepthImageAdapter.*`：`16UC1` / `32FC1` 解码、截断数据报错

fixture 重新生成（换样例或分辨率时）：

```bash
PYTHONPATH=depth_estimation/scripts:<lingbot src> \
  python3 depth_estimation/scripts/make_fixture.py \
    --rgb depth_estimation/testdata/rgb.png \
    --depth depth_estimation/testdata/raw_depth.png \
    --out depth_estimation/testdata/fixture.bin
```

## 实测

样例：上游 `examples/0`（640x480 室内走廊，原始深度 99.5% 有值），
RTX 4090 D，CUDA EP，单次采样，耗时随负载浮动 ±20%。

| 项 | 1610 token（默认） | 3588 token（质量档） |
| --- | --- | --- |
| 推理耗时 | **192 ms** | 704 ms |
| 预处理 / 后处理 | 1.3 ms / 0.5 ms | 1.3 ms / 0.5 ms |
| 细化后有效像素 | 99.7% | 98.8% |
| 深度范围 | 0.95–7.24 m | 0.96–7.26 m |
| ONNX 体积 | 1.29 GB | 1.29 GB |

与上游的一致性（同一张图，逐像素）：

- mask 导出路径 vs 上游丢 token 路径：`0.000e+00`（逐位相同）
- ONNX Runtime vs PyTorch：mean `6.4e-05 m`、p99 `2.8e-04 m`、
  max `9.6e-03 m`（出现在 0.2 m 深度跳变的边缘像素）、mask `5.7e-04`

组件链路（1610 模型）：

```
smoke:     refined=1 masks=1 previews=1 frames=1 sparse=99.5% refined_ratio=99.7% infer=224.1ms
dag-smoke: refined=2 masks=2 previews=2 frames=2 sparse=99.5% refined_ratio=99.7% infer=173.4ms
```

质量档（3588）的导出命令：`--num-tokens 3600`，其余不变，文件名换成
`..._t3588.onnx` 并同步 `conf` 的 `model_path`。

截图：

- `docs/depth_comparison.png`：RGB | 原始深度 | 细化深度（离线回放）
- `docs/depth_component.png`：组件 `/preview` 输出

### 稀疏深度补全

把同一张图的原始深度随机抽稀到 5% / 1%，以及模拟线扫的「每 32 行取 1 行」，
以稠密原始深度当真值，只在**输入缺失的像素**上统计误差（1610 token，CUDA）：

| 输入 | 缺失像素 | 细化覆盖 | MAE | 中位误差 | p90 | <5 cm |
| --- | --- | --- | --- | --- | --- | --- |
| 5% 随机 | 94.5% | 99.5% | 10.33 cm | 1.84 cm | 15.63 cm | 78.8% |
| 1% 随机 | 98.5% | 100.0% | 7.88 cm | 2.53 cm | 16.26 cm | 76.7% |
| 线扫（1.1%） | 98.4% | 99.3% | 12.40 cm | 3.39 cm | 19.21 cm | 67.3% |

同图「常数填充」基线（全填稀疏中位数 2.05 m）：MAE 85.31 cm、RMSE 129.30 cm，
细化把 MAE 降到 10.33 cm。误差按真值深度分档（5% 随机输入）：

| 真值深度 | 占比 | MAE | 中位误差 |
| --- | --- | --- | --- |
| 1–2 m | 47.2% | 1.53 cm | 1.32 cm |
| 2–3 m | 29.9% | 2.43 cm | 1.91 cm |
| 3–4 m | 10.3% | 9.84 cm | 7.25 cm |
| 4–5 m | 6.9% | 26.85 cm | 15.91 cm |
| >5 m | 5.5% | 110.12 cm | 54.27 cm |

结论（事实 + 判断分开）：

- 4 m 以内是 cm 级精度（MAE 1.5–2.4 cm），中位误差 1–2 cm，这一段可用于避障
- 4 m 以外误差快速上升；>5 m 的像素只占 5.5%，却贡献了绝大部分 RMSE，
  去掉最差 1% 后 RMSE 从 51 cm 降到 15.7 cm
- 最大的一簇错误集中在走廊尽头的过曝门口（图上顶部 20% 行占了 85% 的错误像素），
  真值约 5.7 m、模型给 6.4 m。这属于无纹理 + 强光区域，不能当作可用测距
- 补全覆盖率接近 100%，但「填上了」不等于「填对了」，下游按 4 m 以内使用更稳妥

复现：

```bash
# 稀疏样例已在 testdata 里（raw_depth_sparse5 / sparse1 / scanline.png）
/workspace/autonomy/build/autonomy/bin/autonomy.perception_depth_replay \
  --rgb depth_estimation/testdata/rgb.png \
  --depth depth_estimation/testdata/raw_depth_sparse5.png \
  --model depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx \
  --out /tmp/depth_sparse5.png --raw-out /tmp/depth_sparse5.bin

python3 depth_estimation/scripts/eval_completion.py \
  --sparse depth_estimation/testdata/raw_depth_sparse5.png \
  --gt depth_estimation/testdata/raw_depth.png \
  --refined /tmp/depth_sparse5.bin \
  --rgb depth_estimation/testdata/rgb.png \
  --preview /tmp/completion.png
```

`scripts/verify.sh` 里也接了这条：设 `EVAL_PYTHON=<装了 numpy/opencv 的 python>`
即会在单测、回放、组件、DAG 之后多跑一遍 5% 稀疏补全评分。

截图：`docs/depth_completion_sparse.png`（RGB | 稀疏输入 | 细化 | 真值）。

## 配置语义

`conf/depth_estimator.pb.txt`：

| 字段 | 说明 |
| --- | --- |
| `model_path` | ONNX 图路径，相对当前工作目录解析 |
| `execution_provider` | `cuda`（默认，缺失时自动回退 CPU） |
| `input_width` / `input_height` | 必须与导出分辨率一致（640x480） |
| `num_tokens` | 记录用；真实 token 预算固化在 ONNX 内，改名时同步 |
| `depth_scale` | 整型深度换算系数：`16UC1` 毫米填 1000 |
| `min_depth` / `max_depth` | 有效范围与伪彩色映射范围（默认 0.1–6 m） |
| `mask_threshold` | mask 二值化阈值，默认 0.5 |
| `publish_preview` / `preview_every_n` | 预览开关与抽帧 |

## 维护与扩展

| 层 | 文件 | 变更场景 |
| --- | --- | --- |
| 参数 | `depth_estimator_config.hpp` | 新增字段、校验规则 |
| 图像 IO | `depth_image_adapter.*` | 新编码（`bgra8`、`64FC1`…） |
| 预处理 | `depth_preprocess.*` | letterbox 策略、归一化 |
| 推理 | `depth_estimator_network.*` | 换模型、TensorRT、fp16 |
| 后处理 | `depth_postprocess.*` | mask 策略、伪彩色、点云输出 |
| 编排 | `depth_estimator.*` | 多帧缓存、与其它感知模块串联 |
| IO | `depth_estimator_component.*` | 新 topic、消息格式 |
| 导出 | `scripts/lb_depth_runtime.py` | 上游注意力/掩码实现变化时同步 |

换分辨率或换权重：改 `export_onnx.py --width/--height`（必要时
`--num-tokens`），同步 `conf` 的 `input_width/input_height`，再跑
`make_fixture.py` 与单测。

若上游改了 `depth_masking` 的判据，需要同步 `build_token_mask()` 里的
`valid_depth_range` 与「patch 内至少一个有效像素」规则，否则数值对齐会失败。
