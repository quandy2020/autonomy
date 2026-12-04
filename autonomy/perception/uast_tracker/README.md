# UAST tracker

UAST（Unified Autonomous Search and Tracking）跟踪策略的 C++ / ONNX Runtime
部署，作为 `autonomy/perception` 的组件接入 AutoLink。

## 模型来源与边界

- 上游：`UAST/UAST`（commit `1fcf5e0`），权重 `saved/UAST_track/epoch50.pth`。
- 开源 checkpoint 只包含简化版 `UASTNetworkTrack`：
  - 输入 `depth[1,1,96,160]`、`mask[1,1,24,40]`、`obs[1,9,3,5]`
  - 输出 `endstate[1,9,3,5]`（tanh）、`score[1,3,5]`（softplus）
- 论文中的 RGB AlexNet target branch 未随 checkpoint 发布，因此部署以
  **tracked-target mask** 为输入边界；mask 由目标三维位置投影到深度图得到，
  与上游 `test_uast_track.py` 的测试路径一致。
- `models/uast_track.onnx` 由 `scripts/export_uast_onnx.py` 导出，导出时用
  ONNX Runtime 与 PyTorch 对比，最大误差 < 2e-6。

## 结构

```
uast_tracker/
  uast_math.*             lattice primitive / 五次多项式 / 预测反变换
  uast_network.*          ONNX Runtime 会话（depth/mask/obs -> endstate/score）
  uast_tracker.*          预处理、推理、目标重定位、占用栅格搜索、控制采样
  uast_tracker_component.* AutoLink Component（depth + odom -> control/debug）
  uast_offline_replay.cpp 合成走廊闭环回放，输出 PNG
  proto/                  options / control / trajectory
  conf/ dag/ launch/      组件配置、DAG、launch（含 template 版本）
  scripts/                ONNX 导出 + parity fixture
  testdata/               C++ 与 PyTorch 对齐的二进制 fixture
```

## 与 Apollo radar_detection 的对应关系

| Apollo `radar_detection` | 本实现 |
| --- | --- |
| `RadarDetectionComponent : cyber::Component<ContiRadar>` | `UastTrackerComponent : autolink::Component<Image, Odometry>` |
| `Init()` / `Proc()` / `InternalProc()` | `Init()` / `Proc()` + `UastTracker` 算法对象 |
| `RadarComponentConfig` | `UastTrackerComponentConfig` |
| `conf/*_config.pb.txt` | `conf/uast_tracker.pb.txt` |
| `dag/radar_detection_front.dag` | `dag/uast_tracker.dag` |
| `launch/radar_detection.launch` | `launch/uast_tracker.launch` |
| `CYBER_REGISTER_COMPONENT` | `AUTOLINK_REGISTER_COMPONENT` |

AutoLink 是 autonomy 仓库内的 Cyber 等价运行时，组件生命周期、DAG 加载、
reader/writer 和 conf 组织方式与 Apollo 一致；算法部分不放在 component 内，
而是下沉到 `UastTracker`，对应 Apollo 的 `RadarObstaclePerception`。

## 论文模块对应

| 论文模块 | 实现 |
| --- | --- |
| Target Branch（RGB + template -> response -> bbox/mask） | `TemplateTargetBranch`：多尺度 NCC 模板匹配；AlexNet 权重未随开源 checkpoint 发布，接口保留 |
| Depth Branch（ResNet-18） | 导出 ONNX 的 `YopoBackbone` |
| Guidance point（bbox 中心 + 深度中值） | `uast_tracker.cpp` 的 bbox 中心区域 + median depth 反投影 |
| Kalman 短时预测 / 新息门限 | `TargetFilter`（6 维常速度模型，3σ gate） |
| 搜索策略（随机采样最远点 / 螺旋 / 半径 1.5x 扩展） | `SearchForTarget` + 2D 占用栅格 |
| Control Network（15 primitive + score + 五次多项式） | ONNX `YopoHead` + `Poly5` |

## 组件接口

Readers：

| 顺序 | 类型 | 默认 channel |
| --- | --- | --- |
| 1 | `sensor_msgs/Image` | `/camera/depth/image_rect_raw` |
| 2 | `nav_msgs/Odometry` | `/odom` |

可选 reader（`target_topic`）：`nav_msgs/Odometry`，用于外部目标位置。

Writers：

| channel | 类型 | 说明 |
| --- | --- | --- |
| `/uast/control/position_command` | `UastControlCommand` | 50 Hz 位置/速度/加速度 + yaw |
| `/uast/debug/trajectory` | `UastTrajectory` | 最优轨迹采样点 + 15 个 primitive 终点/cost |
| `/uast/debug/preview` | `sensor_msgs/Image` | depth/mask、primitive fan、占用栅格、cost 面板 |
| `/uast/debug/occupancy` | `sensor_msgs/Image` | 2D 占用栅格（搜索模式） |

## 构建

```bash
docker exec -it SpaceHero bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy --cmake-args -DBUILD_TEST=ON
```

## 运行

```bash
cd /workspace/autonomy/install/autonomy/share/autonomy/perception
/workspace/autonomy/install/autonomy/bin/autonomy.perception \
  --conf uast_tracker.pb.txt   # 需由 DAG/launch 启动时使用 dag/uast_tracker.dag
```

组件由 mainboard 按 `dag/uast_tracker.dag` 加载；独立算法回放：

```bash
/workspace/autonomy/install/autonomy/bin/autonomy.perception_uast_replay \
  --model uast_tracker/models/uast_track.onnx \
  --out /tmp/uast --mode track --frames 90
```

## 验证

```bash
UAST_MODEL_PATH=... UAST_FIXTURE_PATH=... \
  ./build/autonomy/autonomy.perception.uast_tracker_test
```

测试覆盖：lattice 几何、五次多项式边界条件、`pred_to_endstate` 与 Python
逐元素对齐、ONNX Runtime 与 PyTorch 输出对齐、Kalman 常速度预测、模板 target branch 匹配。当前 6 个测试全部通过。

组件级 smoke（直接构造组件并喂 60 帧合成深度/里程计）：

```bash
cd install/autonomy/share/autonomy/perception
LD_LIBRARY_PATH=../../lib:${LD_LIBRARY_PATH} \
  ../../bin/autonomy.perception_uast_stub
# smoke: processed=60 controls=339 trajectories=60 previews=30
```

模板 target branch 模式（RGB + template -> bbox）：

```bash
LD_LIBRARY_PATH=../../lib:${LD_LIBRARY_PATH} \
  ../../bin/autonomy.perception_uast_stub --template
# smoke: processed=60 controls=399 trajectories=60 previews=30 visible=59
```

## 效果

跟踪模式（深度 + 目标 mask、primitive fan、40 m 占用栅格切片）：

![track](docs/uast_track_preview.png)

目标丢失后的搜索模式（目标不可见，2D 栅格给出走廊和立柱）：

![search](docs/uast_search_preview.png)
