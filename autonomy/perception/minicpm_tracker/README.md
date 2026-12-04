# minicpm_tracker

MiniCPM-RobotTrack（OpenBMB，0.9B 跟踪 VLA）的 C++ / AutoLink 部署。

- 权重：<https://huggingface.co/openbmb/MiniCPM-RobotTrack>（Apache-2.0）
- 源码：<https://github.com/OpenBMB/MiniCPM-Robot>，子目录 `MiniCPM-RobotTrack/`

## 两种模式

| 模式 | 配置 | 说明 |
| --- | --- | --- |
| native | `conf/minicpm_tracker_native.pb.txt` | C++ 进程内跑 DINOv3 + SigLIP + 0.5B policy ONNX |
| http | `conf/minicpm_tracker.pb.txt` | C++ 客户端调用官方 `/eval_dual` 服务 |

`server_url` 为空且 `policy_onnx` 非空时走 native，否则走 http。

## native 管线

```text
RGB 640x480
  -> resize 384x384 BICUBIC + ImageNet 归一化
  -> dino_patch.onnx    DINOv3 ViT-S/16 -> 576 x 384
  -> siglip_patch.onnx  SigLIP so400m/14 -> 576 x 1152（27x27 -> 24x24 自适应池化）
  -> concat -> 576 x 1536
  -> 2x2 平均池化 -> 4 coarse tokens
  -> 8x8 平均池化 -> 64 fine tokens
  -> minicpm_policy.onnx  31 帧历史 x4 + 64 + 文本 embedding
                          -> MiniCPM4-0.5B（24 层）-> funnel head
  -> 8 x [x, y, yaw]
  -> waypoint controller（direct, wp_idx=1）-> vx / vy / wz
```

历史缓冲 31 帧 coarse token，不足时用首帧补齐，与官方
`VisionFeatureCacher` 一致。时间 marker 在 ONNX 图内静态插入；文本走
MiniCPM byte-level BPE（`tokenizer.bin`，73440 vocab / 104297 merges）。

## 资源

| 文件 | 大小 | 来源 |
| --- | --- | --- |
| `models/dino_patch.onnx` | 83 MB | `facebook/dinov3-vits16-pretrain-lvd1689m`（ModelScope 镜像） |
| `models/siglip_patch.onnx` | 1.6 GB | `google/siglip-so400m-patch14-384` |
| `models/minicpm_policy.onnx` | 1.7 GB | `openbmb/MiniCPM-RobotTrack` + 静态 marker 封装 |
| `models/tokenizer.bin` | 2.6 MB | 由 `tokenizer.json` 导出的二进制词表 |

导出：

```bash
python3 scripts/export_policy_onnx.py --checkpoint <hf_dir> --out models
python3 scripts/export_vision_onnx.py --dino <dino_dir> --siglip <siglip_dir> --out models
python3 scripts/make_fixture.py --checkpoint <hf_dir> --vision-dir models \
        --policy models/minicpm_policy.onnx --out testdata
```

`tokenizer.bin` 避免在组件内引入 nlohmann::json：autolink 也编译了
nlohmann，模板符号会在动态链接时互相覆盖并崩溃。

## 组件接口

Reader：`/camera/color/image_raw`（`sensor_msgs/Image`，`bgr8`/`rgb8`）

Writer：

- `/minicpm/control/velocity`（`MiniCpmControlCommand`：vx/vy/wz + 8 waypoints）
- `/minicpm/debug/state`（`MiniCpmTrackerState`：native/vision_ms/policy_ms）
- `/minicpm/debug/preview`（waypoint 叠加图）

## 构建与运行

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy \
  --cmake-args -DOnnxRuntime_ROOT=/workspace/autonomy/.deps/onnxruntime-gpu-cpp
```

native 需要 GPU 版 ONNX Runtime（CPU 包没有 CUDA provider）。GPU SDK 只有
`lib`，需要合并一个带 `include` 的前缀：

```bash
mkdir -p .deps/onnxruntime-gpu-cpp/lib
ln -s .../onnxruntime-linux-x64-1.23.2/include .deps/onnxruntime-gpu-cpp/include
cp -a .../onnxruntime-gpu-1.23.2/lib/*.so* .deps/onnxruntime-gpu-cpp/lib/
```

启动：

```bash
scripts/run_native.sh     # mainboard + dag/minicpm_tracker_native.dag
```

`run_native.sh` 把 GPU SDK 的 `lib` 放在 `LD_LIBRARY_PATH` 最前，保证 core 与
`libonnxruntime_providers_cuda.so` 同源；混用 CPU core 会在
`Ort::Session::Run` 里段错误。

## 验证

```bash
./build/autonomy/bin/autonomy.perception.minicpm_tracker_test   # http JSON
./build/autonomy/bin/autonomy.perception.minicpm_native_test    # 分词/池化/端到端
../../bin/autonomy.perception_minicpm_stub                      # mock 服务
LD_LIBRARY_PATH=... ../../bin/autonomy.perception_minicpm_stub --native
```

实测（RTX 4090 D，CUDA EP）：

```text
native=73 vision_ms=36.32 policy_ms=8.75 smoke: processed=20 controls=74
```

- DINOv3 + SigLIP：31–36 ms（含 384x384 预处理与 24x24 池化）
- 0.5B policy：8–9 ms
- 单帧约 40–45 ms（20 FPS 以上），官方 Go2 为 5 FPS / 180 ms

精度：

```text
MiniCpmTokenizer.MatchesHuggingFace   ids 完全一致
MiniCpmNative.PoolMatchesReference    2x2 / 8x8 池化误差 < 1e-5
MiniCpmNative.EndToEndMatchesFixture  waypoint 最大误差 0.0143
```

## 边界

- native 使用真实 DINOv3 + SigLIP 权重，不是零特征占位。
- Hugging Face 上 DINOv3 需要接受 license；本实现从 ModelScope 的
  `facebook/dinov3-vits16-pretrain-lvd1689m` 镜像获取同一份 ViT-S/16 权重。
- http 模式保留为官方推荐的服务端部署路径。

## 截图

- `docs/minicpm_native_preview.png`：native 模式叠加图
- `docs/minicpm_mock_preview.png`：http 模式（mock 服务）
