# YOLO detector

YOLO26 RGB 感知，作为 `autonomy/perception` 的一个 AutoLink 组件接入。
启用的 `tasks`（detect / track / instance / pose / classify / obb / semantic / depth）
在同一次 `Proc(RGB)` 里运行，Detect 与 Track 在同一模型时复用本帧检测。

## 结构

```
yolo_detector/
  yolo_detector_component.*   AutoLink Component<Image>
  conf/                       protobuf options
  dag/                        mainboard graph
  launch/                     autolink launch
```

## 运行

工作目录为 ONNX 资产根（含 `models/`、`labels/`）：

```bash
export AUTOLINK_LIB_PATH=<install>/lib
export AUTOLINK_CONF_PATH=<perception>
<mainboard> -d <perception>/dag/yolo_detector.dag --disable_plugin_autoload
```

裁剪头：在 `conf/yolo_detector.pb.txt` 里把对应 `tasks { enable: false }`。
默认机器人栈用 `conf/perception.pb.txt` 的 `engine` 段（人员检测 + 跟踪）。
YOLO26 `TASK_DEPTH` / `TASK_SEMANTIC` 在 `conf/yolo_detector.pb.txt`。
