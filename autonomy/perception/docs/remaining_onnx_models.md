# 其余感知模型的 C++ ONNX 部署

在 SpaceHero 中，模型、样例及验收文件位于 `/workspace/autonomy/data/perception_onnx/remaining/`，源码继续使用 `engine/`、`models/`、`tasks/`、`conf/`、`dag/`、`launch/` 和 `docs/`。不使用 `deployment/`，也不把权重放进 Git。在线执行由 C++、ONNX Runtime 和 AutoLink 完成，无需运行 Python 或 ROS 节点；资产导出、对照计算及部分样例张量的离线准备另行进行。

## 启动

```bash
cd /workspace/autonomy/data/perception_onnx
prefix=/workspace/autonomy/install/autonomy
perception="$prefix/share/autonomy/perception"
export AUTOLINK_CONF_PATH="$perception" AUTOLINK_LIB_PATH="$prefix/lib"
```

CPU 可直接使用，CUDA 按 [ONNX 部署与 Autoviz](onnx_deployment.md#cpu-与-cuda) 设置 `AUTONOMY_PERCEPTION_ONNX_EP` 和 GPU Runtime 库路径。建议各服务单独进程；一个服务主动绑定单个 GPU Runtime，所有模型同时运行的吞吐未验收。

## MoGe-2 ViT-S：逐帧深度和 Autoviz

```bash
"$prefix/bin/mainboard" -d "$perception/dag/onnx_moge.dag" --disable_plugin_autoload
# 另一个终端打开可视化（同一 AutoLink 环境）
"$prefix/bin/autoviz" --no-ws -c "$perception/conf/onnx_moge.autoviz"
# 无相机时，从另一个终端回放测试图像
"$prefix/bin/autonomy.perception_image_replay" --hz 4 --frames 20 \
  --sample /camera/color/image_raw=inputs/bus.jpg
```

使用 [MoGe-2 官方 ONNX](https://huggingface.co/Ruicheng/moge-2-vits-normal-onnx) 的 ViT-S 模型，仅将 `num_tokens` 固定为 1800 和解析 518×518 张量尺寸。C++ 从点图、掩码和模型的 `scale` 还原米制深度，输出源图大小的 `32FC1` 到 `/perception/onnx/moge/depth`；`.../preview` 是彩色图。原图回放的深度估计不是相机标定或测量精度报告。

## 通用 C++ 对象推理服务

为下列每个模型，在一个终端运行对应配置，看到 `Object inference ready` 后，在另一个相同工作目录与 AutoLink 环境的终端调用客户端。例如：

```bash
"$prefix/bin/autonomy.perception_object" "$perception/conf/onnx_sam2_object.pb.txt"
```

客户端输出目录应已存在且不含同名输出。框和点采用源图像像素坐标；二进制张量是目标主机字节序连续存储。`--tensor` 可重复，格式为 `f32|i32|i64|u8:名称=文件`；也可用 `--request` 传既有 `ObjectInferenceRequest` protobuf 文件。

### SAM 2.1 Hiera-T

```bash
out=$(mktemp -d /tmp/sam2-output.XXXXXXXX)
"$prefix/bin/autonomy.perception_object_client" --service /perception/onnx/sam2/infer \
  --sam2-image inputs/bus.jpg --box 24 222 806 776 \
  --expect masks iou_predictions --output-dir "$out"
```

可改用 `--point 405 450` 单个正点。这份 [SAM 2.1 导出](https://huggingface.co/vietanhdev/segment-anything-2.1-onnx-models/tree/6a3ac868340a3196a349050a6efae22a5acc0330) 的编码器、解码器在 AutoLink 服务中串接。客户端 C++ 负责缩放提示、归一化、按预测 IoU 选掩码、还原原图大小，并生成 `mask.png`、`overlay.png`。本配置是图像点/框提示，不包含 GroundingDINO 文本提示或视频记忆跟踪。

### DeFM ViT-S/14

配置 `onnx_defm_object.pb.txt`，服务 `/perception/onnx/defm/infer`。输入 `depth_metric` 是 `[1,1,480,640]` 米制 `float32`；输出 `normalized_depth [1,3,224,224]`、`patch_tokens [1,256,384]`、`global_feature [1,384]`。

`models/defm-vits14/` 保存官方权重导出的 ONNX、来源清单和独立比对样例。部署到控制侧时应继续使用 `models/defm/DefmEncoder`，它核对深度单位、标定和采集期限；通用张量服务只用于已准备好输入的回放，不加入控制策略。

### FlashOcc M1

配置 `onnx_flashocc_object.pb.txt`，服务 `/perception/onnx/flashocc/infer`。输入为 `img:f32 [6,3,256,704]` 和标定对应的 `ranks_depth`、`ranks_feat`、`ranks_bev`（均为 `i32`）；输出 `cls_occ_label:i64 [1,200,200,16]`。用 [FlashOcc C++ 发布样例](https://github.com/hitumwangli/TRT_FlashOcc/tree/1ce617e7af8bd6d8706bdc85f88ff74b6af7f8e7) 的 M1 图，保留其原有编码器和头部权重，用标准 ONNX 的加和替换 `mmdeploy::bev_pool_v2`，不需要 TensorRT 插件。

```bash
f=remaining/fixtures/flashocc-m1-bgr
out=$(mktemp -d /tmp/flashocc-output.XXXXXXXX)
"$prefix/bin/autonomy.perception_object_client" --service /perception/onnx/flashocc/infer \
  --tensor "f32:img=$f/img.bin" --tensor "i32:ranks_depth=$f/ranks_depth.bin" \
  --tensor "i32:ranks_feat=$f/ranks_feat.bin" --tensor "i32:ranks_bev=$f/ranks_bev.bin" \
  --expect cls_occ_label --output-dir "$out"
```

固定样例的六路原图和标定保存在 `fixtures/flashocc/`。M1 发布示例在相同裁剪取样后按 **BGR** 顺序归一化，张量布局为 `[N,C,H,W]`；`fixtures/flashocc-m1-bgr/` 按该约定生成，原 `fixtures/flashocc-m1/` 为旧 RGB 对照，不用于当前展示。通用张量服务不自动换色；准备新输入时必须保持相机顺序、图像变换与投影索引一致。

Autoviz 回放同时显示六路实际输入、按最高非空体素着色的俯视图和近场三维体素；`17` 表示空闲。颜色和投影不修改模型输出。固定样例没有逐体素真值，CPU/CUDA 标签一致率仅用于检查部署一致性，不是精度指标。运行端尚未接车载相机同步、在线标定更新或三维体素话题。M0 导出在该样例上给出空间恒定的标签，未作为上线配置或成功案例。

### Boxer 三维框

配置 `onnx_boxer_object.pb.txt`，服务 `/perception/onnx/boxer/infer`。使用 [BoxerNet 官方权重](https://huggingface.co/facebook/boxer/tree/bbe46a3b8546526410827f01b4e6b2e73820a6b2)，C++ 推理包含 DINOv3 与 BoxerNet 的前向。样例为 Open3D SampleRedwood RGB-D、其内参与位姿，二维提示是人工标注的椅子框，不代表自动检测链路已联调。

```bash
f=remaining/models/boxer-rgbd
out=$(mktemp -d /tmp/boxer-output.XXXXXXXX)
args=()
for t in image depth_patches ray_encoding proposals class_ids voxel_pose; do
  args+=(--tensor "f32:$t=$f/$t.bin")
done
"$prefix/bin/autonomy.perception_object_client" --service /perception/onnx/boxer/infer \
  --frame redwood_z_up "${args[@]}" --output-dir "$out"
```

返回现有 AutoMsgs `Detection3DArray`。三维框落在该样例的 `redwood_z_up` 坐标系；上车须提供实际标定、深度、重力对齐后的位姿及二维提示，不能照搬测试坐标系。没有把样例二维框当成真实的自动检测数据，也没有验证房间长期 ID 或跨帧融合。

### RRCE 房间轮廓

配置 `onnx_rrce_object.pb.txt`，服务 `/perception/onnx/rrce/infer`。使用 [RRCE 899 官方 checkpoint](https://github.com/sxy370921/RRCE_2D/tree/2c8eab2293025ff03f9828a1b9420e18a1b8dea5)；导出保留 Deep Snake 推理和 DCNv2 的权重及偏移，将 DCNv2 表达为 ONNX 标准算子。客户端直接读取上游规范化 512×512 地图图像；此导出不接受任意尺寸、未规范化的原始 `OccupancyGrid`。声明的分辨率、左下角原点及航向用于恢复 `frame` 下的轮廓和旋转矩形。

```bash
out=$(mktemp -d /tmp/rrce-output.XXXXXXXX)
"$prefix/bin/autonomy.perception_object_client" --service /perception/onnx/rrce/infer \
  --rrce-map remaining/upstream/rrce/Room_contour_extraction/Maps_demo/2.png \
  --frame rrce_demo_map --resolution .05 --origin-x 1.4 --origin-y -3.0 --yaw .55 \
  --output-dir "$out"
```

`rooms.png` 是实际模型轮廓的叠加图。12/4 是两张样例的预测轮廓数，不是已标注的真实房间数；同一张图可有重叠预测。验收的分辨率和原点是坐标变换测试参数，不等于原始样例的实测尺度。

## 验收边界

- 这六个模型补齐 `perception` 现有 C++ 模型和 RRCE 房间图服务。已有 YOLO26 / SegFormer 配置不变。包内旧的 Python ReID / depth completion 用法示例只约定外部模型输入输出，不属于这里已注册的模型；文档中的 FoundationPose 和 Grounding SAM 2 也不是本次已上线的相机工作流。
- 验证分别覆盖真实权重、样例、C++ API / AutoLink、非空有效结果和参考对照。MoGe 在 Autoviz 中做了实时消息订阅验证；另可用 `conf/onnx_models_review.autoviz` 复看六个模型的已验证结果，回放不是直播，也不代表模型精度或运行帧率。

## Autoviz 六路结果回放

`remaining/review/` 存放这一次的六份输出预览。这些图来源于 C++ 推理结果；部分图由离线渲染器从结果生成。在相同 AutoLink 环境下分别运行：

```bash
"$prefix/bin/autoviz" --no-ws -c "$perception/conf/onnx_models_review.autoviz"
```

```bash
names=(moge sam2 defm flashocc boxer rrce)
args=()
for name in "${names[@]}"; do
  args+=("/perception/onnx/review/$name=remaining/review/$name.png")
done
"$prefix/bin/autonomy.perception_image_replay" --hz 2 --sample "${args[@]}"
```

模型 ONNX 的 SHA-256 清单为 `remaining/reports/runtime-models.sha256`。在 `remaining/models/` 用 `sha256sum -c ../reports/runtime-models.sha256` 检查。
