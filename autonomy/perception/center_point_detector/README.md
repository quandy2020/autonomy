# center_point_detector

CenterPoint 3D 激光雷达检测的 C++ / ONNX Runtime / AutoLink 部署，
算法与工程组织参考 Autoware。

- 上游算法：`autoware_universe/perception/autoware_lidar_centerpoint`
- 模型权重：<https://huggingface.co/AutowareFoundation/lidar_centerpoint>（`base` 变体）

## 与 Autoware 的对应关系

| Autoware | 本实现 |
| --- | --- |
| `preprocess/preprocess_kernel.cu` | `center_point_voxelizer.cpp`（CPU，确定性顺序） |
| `network/scatter_kernel.cu` | `center_point_network.cpp` 内 scatter |
| `lib/centerpoint_trt.cpp`（TensorRT） | `center_point_network.cpp`（ONNX Runtime + CUDA EP） |
| `postprocess/postprocess_kernel.cu` | `center_point_postprocess.cpp` |
| `postprocess/circle_nms_kernel.cu` | `CenterPointPostprocess::CircleNms` |
| `src/node.cpp`（ROS 2 node） | `center_point_detector_component.cpp`（AutoLink 组件） |
| `config/*.param.yaml` | `conf/center_point_detector.pb.txt` |

## 模型

Autoware `base` 变体（nuScenes + TIER IV 数据训练，5 类）：

```
pts_voxel_encoder.onnx       (N, 32, 9)  -> (N, 1, 32)
pts_backbone_neck_head.onnx  (1, 32, 480, 480)
   -> heatmap (1,5,480,480)  reg (1,2)  height (1,1)
      dim (1,3)  rot (1,2)  vel (1,2)
```

- 点云范围 `[-76.8,-76.8,-4, 76.8,76.8,6]`，体素 `0.32 x 0.32 x 10`，
  最多 40000 体素、每体素 32 点
- 9 维体素特征 = `x,y,z,intensity` + 体素内均值 `x,y,z` + 体素中心偏移 `x,y`
- 头输出 480x480 网格（base 的 `downsample_factor=1`）

## 组件接口

Reader：`/lidar/points`（`sensor_msgs/PointCloud2`，需要 `x/y/z` FLOAT32，
`intensity` 可选）

Writer：

- `/perception/center_point/detections`（`vision_msgs/Detection3DArray`）
- `/perception/center_point/frame`（`CenterPointFrame`：速度、各段耗时、
  voxel 数、NMS 前候选数）
- `/perception/center_point/preview`（BEV 图：点云 + 旋转框 + 耗时）

## 构建与运行

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy \
  --cmake-args -DOnnxRuntime_ROOT=/workspace/autonomy/.deps/onnxruntime-gpu-cpp

cd install/autonomy/share/autonomy/perception
LD_LIBRARY_PATH=/workspace/autonomy/.deps/onnxruntime-gpu-cpp/lib:$LD_LIBRARY_PATH \
  /workspace/autonomy/install/autonomy/bin/mainboard -d dag/center_point_detector.dag
```

离线回放（KITTI `.bin`，float32 x,y,z,intensity）：

```bash
/workspace/autonomy/install/autonomy/bin/autonomy.perception_center_point_replay \
  --points center_point_detector/testdata/kitti_000000.bin \
  --encoder center_point_detector/models/base/pts_voxel_encoder.onnx \
  --head center_point_detector/models/base/pts_backbone_neck_head.onnx \
  --out /tmp/center_point_bev.png --provider cuda
```

## 验证

一条命令跑完全部检查（安装后，在 `share/autonomy/perception` 下执行）：

```bash
./center_point_detector/scripts/verify.sh
```

等价的手工步骤：

```bash
cd /workspace/autonomy/install/autonomy/share/autonomy/perception
export LD_LIBRARY_PATH=/workspace/autonomy/.deps/onnxruntime-gpu-cpp/lib:/workspace/autonomy/install/autonomy/lib:$LD_LIBRARY_PATH
/workspace/autonomy/build/autonomy/bin/autonomy.perception.center_point_test
/workspace/autonomy/build/autonomy/bin/autonomy.perception_center_point_stub \
    center_point_detector/testdata/kitti_000000.bin

# 主进程 + DAG 链路：mainboard 加载组件，stub 只发点云
GLOG_logtostderr=1 /workspace/autonomy/install/autonomy/bin/mainboard \
    -d dag/center_point_detector.dag &
/workspace/autonomy/build/autonomy/bin/autonomy.perception_center_point_stub \
    center_point_detector/testdata/kitti_000000.bin --publish-only
```

> fixture 与模型路径按当前目录解析，必须在 `share/autonomy/perception` 下运行；
> 在 build 目录直接跑会因找不到 testdata 而全部 skip，却仍然显示 PASSED。

- `CenterPointConfig.NormalizeExpandsThresholds`：阈值表展开与非法配置报错
- `CenterPointTest.VoxelizerMatchesPython`：体素/特征与 numpy 参考逐元素对齐
- `CenterPointTest.EncoderMatchesPython`：pillar 特征与 fixture 对齐
- `CenterPointTest.EndToEndMatchesPython`：NMS 前候选数、最终框与参考实现一致
- 组件 stub：发布 KITTI 帧，检查 Detection3DArray / CenterPointFrame / 预览；
  加 `--publish-only` 时只发点云，用来验证 mainboard + DAG 部署链路

参考实现与 fixture 生成：

```bash
python3 scripts/reference_pipeline.py --model models/base \
  --points kitti_000000.npy --out result.npz --fixture fixture.npz
python3 scripts/make_fixture.py --model models/base \
  --scan testdata/kitti_000000.bin --out testdata/fixture.bin
```

## 与 Autoware 源码的逐项对照

预处理与后处理是 `autoware_lidar_centerpoint` 的 CPU 移植，下列行为逐项对照过上游
`lib/preprocess/preprocess_kernel.cu`、`lib/postprocess/postprocess_kernel.cu` 和
`lib/postprocess/circle_nms_kernel.cu`：

| 行为 | 上游 | 本实现 |
| --- | --- | --- |
| 体素编号按 x 轴翻转、前向优先 | `voxel_index = (grid_x-1-ix)*grid_y+iy` | `center_point_voxelizer.cpp` 同式 |
| 每体素只保留先到的 32 点 | `point_id >= MAX_POINT_IN_VOXEL_SIZE` 丢弃 | `count >= max_points` 跳过 |
| 9 维特征顺序 | `x,y,z,i,mean_x,mean_y,mean_z,center_x,center_y` | 同序，`k >= count` 补 0 |
| 距离分桶阈值索引 | `bucket * class_size + label` | 同式 |
| yaw 门限 | `yaw_norm >= threshold[label]` | 反条件跳过 |
| circle NMS | 分数降序 + `dist2 < threshold^2` 抑制 | `CenterPointPostprocess::CircleNms` |
| 尺寸解码 | `length=exp(dim[1])`、`width=exp(dim[0])` | 同序 |

同一帧分别在 CPU EP 与 CUDA EP 上推理，6 个框的位置、尺寸、朝向完全一致，
只有一处分数差 0.001（fp 累加顺序），说明形状处理与 scatter 不依赖执行后端。

## 说明

- 体素化在 CPU 上按输入顺序确定性执行，便于与 Python 对齐；后续可替换为
  CUDA 版而不影响接口
- Autoware 的 `detection_class_remapper`（按面积 CAR→TRUCK→TRAILER）未启用：
  5 类模型没有 TRAILER，直接输出 CAR/TRUCK/BUS/BICYCLE/PEDESTRIAN
- `vel_x/vel_y` 来自 CenterPoint 的 vel 头，单位 m/s

## 配置语义

`conf/center_point_detector.pb.txt` 里几张表和模型强相关，修改时保持自洽：

| 字段 | 说明 |
| --- | --- |
| `class_names` | 输出类别顺序，数量必须等于 head 的类别通道数（base 为 5） |
| `distance_bin_upper_limits` | 径向距离分桶上界，必须升序 |
| `score_thresholds` | 可写 5 个（每类一个，套用到所有距离桶），或 20 个（桶优先 `[bucket][class]`）；留空按 0.35 填充 |
| `yaw_norm_thresholds` | 可写 1 个（所有类共用）或 5 个（每类一个） |
| `point_cloud_range` / `voxel_size` / `downsample_factor` / `encoder_in_feature_size` | 必须与 `ml_package.param.yaml` 一致 |

`CenterPointConfig::Normalize()` 负责展开与校验上面这些表，非法配置会在
`Init()` 里直接报错，而不是在推理时才失败。

## 维护与扩展

代码按职责分层，替换或扩展时只动对应文件：

| 层 | 文件 | 变更场景 |
| --- | --- | --- |
| 参数 | `center_point_config.*` | 新增字段、阈值展开规则 |
| 预处理 | `center_point_voxelizer.*` | CUDA 体素化、特征维度变化 |
| 推理 | `center_point_network.*` | 换模型、TensorRT、batch>1 |
| 后处理 | `center_point_postprocess.*` | 解码/NMS 策略、类别重映射 |
| 编排 | `center_point_detector.*` | 多帧缓存、跟踪衔接、可视化 |
| IO | `center_point_detector_component.*` | 新 topic、消息格式 |

换模型变体（`tiny` / `short_range` / `sigma`）：

1. 把对应目录的 `pts_voxel_encoder.onnx`、`pts_backbone_neck_head.onnx`
   放进 `models/<variant>/`
2. 按该目录的 `ml_package.param.yaml` 改 conf 里的
   `point_cloud_range`、`voxel_size`、`downsample_factor`、`class_names`、
   `distance_bin_upper_limits`、`score_thresholds`、`yaw_norm_thresholds`
3. 用 `scripts/make_fixture.py` 重新生成 fixture 并跑单测

新增类别时同步改 `class_names`、`score_thresholds`（`桶数 × 类数` 或
`类数`）、`yaw_norm_thresholds`，然后重新导出 fixture。

## 实测（KITTI 000000，115384 点，RTX 4090 D）

以下为单次采样，耗时随负载浮动 ±20%。

```
points=115384 voxels=7132 raw=14 boxes=6
pre=3.1ms enc=8.6ms head=19.4ms post=5.8ms      # 离线回放，CUDA EP
```

组件链路，CUDA EP。stub 进程内直连组件：

```
smoke: points=115384 frames=3 detections=18 previews=3
       voxels=7132 boxes=6 pre=2.5ms enc=4.3ms head=19.1ms post=3.2ms
```

mainboard 加载 dag/center_point_detector.dag、stub 只发点云：

```
dag-smoke: points=115384 frames=5 detections=30 previews=5
           voxels=7132 boxes=6 pre=2.4ms enc=5.6ms head=20.7ms post=6.1ms
```

与 numpy 参考实现的一致性：

- 体素特征逐元素最大误差 `7.5e-06`
- 端到端 6 个框（CAR/PEDESTRIAN）坐标、尺寸、朝向、分数与 Python 完全一致

检测结果（KITTI 000000）：

| 类别 | 分数 | 位置 (m) | 尺寸 l×w×h (m) |
| --- | --- | --- | --- |
| CAR | 0.626 | 8.16, 13.64, -0.22 | 4.63 × 2.02 × 1.88 |
| CAR | 0.405 | -42.13, 34.37, -1.15 | 4.09 × 1.83 × 1.55 |
| CAR | 0.404 | -39.51, 34.44, -1.27 | 3.95 × 1.76 × 1.51 |
| PEDESTRIAN | 0.379 | -25.83, 25.40, -0.24 | 0.74 × 0.65 × 1.83 |

截图：

- `docs/center_point_bev.png`：离线回放 BEV
- `docs/center_point_component.png`：组件发布的 BEV 预览
