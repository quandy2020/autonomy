# Autonomy Perception

工程文档见 [感知指南](../../docs/source/03_autonomy/perception/00_guide.md)。

> Open robots for everyone.

## Layout

```text
perception/
  yolo_detector/      # RGB YOLO：engine / inference / models / tasks / conf / dag / launch
  uast_tracker/
  minicpm_tracker/    # MiniCPM-RobotTrack：VLM 策略推理
  center_point_detector/  # CenterPoint 3D 激光雷达检测（ONNX Runtime + AutoLink）
  depth_estimation/       # LingBot-Depth RGB-D 深度融合（ONNX Runtime + AutoLink）
  room_segmentation/
```

## YOLO detector — YOLO26

`YoloDetectorComponent` decodes enabled heads in one `Proc(RGB)`. Detect uses
a YOLO26 end-to-end export with float32 `output0 [1,N,6]` (xyxy, score, class
index). Track associates those boxes in the same component when `TASK_TRACK`
shares the detect model. Default `perception.pb.txt` runs detect + track.

Default `perception.dag` loads one `libperception_onboard.so` component.
Disable a head with `tasks { enable: false }`. `libbase_component.so`
(`autonomy::perception::base::Component`) remains the multi-task alias.

Before starting the bundled launch, set the YOLO26 engine path in
`conf/perception.pb.txt`. The sample TensorRT profile uses 640×640. Its
one-entry class list exposes COCO person index 0.

```bash
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export AUTOLINK_DAG_PATH=$PWD/autonomy
export AUTOLINK_CONF_PATH=$PWD/autonomy/perception/yolo_detector
export AUTOLINK_LIB_PATH=/workspace/autonomy/build/autonomy/lib
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/perception/yolo_detector/launch
autolink launch start perception.launch
```

## Traversability semantics

`TASK_SEMANTIC` publishes `sensor_msgs.Image` on
`/perception/base/semantic`. Each mono8 pixel is a class index in the
export's label order. Class 255 denotes unknown. The image has the original
RGB dimensions, timestamp and optical frame. Semantic inference runs
independently of the tracking and depth outputs.

YOLO26 semantic exports consume RGB NCHW with [0,1] letterbox
normalization. The decoder accepts a class map `[1,H,W]` or logits
`[1,C,H,W]` (2–255 classes) and restores source geometry.

## Optional model configuration

The Python entry points accept arguments directly or accept a user-supplied
JSON file through `--conf`. Model weights are specified explicitly.

- `depth_completion.py` accepts an ONNX model with float32 NCHW inputs
  `rgb` in [0,1] and `sparse_depth` in metres, and an output `depth`
  at the source resolution. It preserves valid measured depth.

Optional classification, OBB, keypoint and instance segmentation heads are
`tasks` on the same `YoloDetectorComponent`. Weights must match the decoder's
tensor and class order.

Sessions are declared under `models`. Enabled tasks reference a session by
`model_id`. Existing task configs with inline `model_path` remain supported.

## Source layout

`yolo_detector/` owns the AutoLink class, RGB engine, inference, YOLO tasks,
proto, conf, dag and launch. Default launch reads the `engine` section in
`yolo_detector/conf/perception.pb.txt`.

The CMake plugin targets are `perception_onboard` (`libperception_onboard.so`)
and `perception_core` (`libbase_component.so`). Start `perception.launch` for
camera tasks.

YOLO-style tasks and semantic segmentation accept an optional task
`output_name` to select a graph output with the same tensor contract.
Instance segmentation also accepts `mask_output_name`. YOLO26 depth uses
`DEPTH_BACKEND_YOLO26` and a single metric depth map.
