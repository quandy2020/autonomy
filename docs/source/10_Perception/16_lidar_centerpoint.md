# 激光 3D 检测（CenterPoint）

相机给语义，激光给几何。CenterPoint 从一帧点云里直接回归出带朝向的三维框，五个类别：车、卡车、
公交、自行车、行人。实现在 `autonomy/perception/center_point_detector/`，上游算法与工程组织对齐
Autoware 的 `autoware_lidar_centerpoint`，预处理与后处理是它的 CPU 移植。

![点云到旋转框的五段：体素化、编码、散列、头部、解码与 NMS](images/fig_centerpoint.png)

上面一排是五段，箭头之间没有分支：体素化在 CPU 上按输入顺序确定执行，其余全在 ONNX Runtime 里。
下面三块分别是体素编号与特征、六个头的解码公式、圆心 NMS 的判据，右下角是同一帧的实测耗时。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| 室外道路上的车与人 | 首选 | 5 类模型按 nuScenes 与 TIER IV 数据训练 |
| 需要朝向与尺寸 | 适用 | 输出 `yaw` 与 `l×w×h`，可直接画旋转框 |
| 需要速度 | 有条件可用 | `vel_x/vel_y` 来自模型的速度头，不是滤波结果 |
| 室内小物体、桌面级场景 | 不适用 | 体素 0.32 m、范围 ±76.8 m，分辨率与近场都不匹配 |
| 只有深度图、没有激光 | 不适用 | 输入必须是 `PointCloud2` |

## 算法

### 体素化

点云先按固定网格离散。范围由 `point_cloud_range` 给出（缺省 $[-76.8, -76.8, -4,\ 76.8, 76.8, 6]$），
体素边长 $0.32 \times 0.32 \times 10$ m，于是平面网格是

$$
n_x = \frac{76.8 - (-76.8)}{0.32} = 480, \qquad n_y = 480
$$

每个点的格子索引按 $i = \lfloor (p - p_{\min}) / \Delta \rfloor$ 算，越界点夹到边界。写进伪图的顺序做了
一次翻转——**前向优先**：

$$
\text{cell} = (n_x - 1 - i_x)\, n_y + i_y
$$

这条与上游 `voxel_index = (grid_x-1-ix)*grid_y+iy` 逐字对应。不翻转的话，散列回伪图后前后方向会反，
训练权重就全部错位，而推理照样出结果——这是最容易「看起来正常但全错」的一处。

每个体素最多收 32 个点，超出直接丢弃（不是随机采样、也不保留最近点），所以结果依赖点云顺序：
同一份数据换了排列，同一个体素里留下的点可能不同。

### 九维特征

每个体素内的点被压成 9 维，顺序固定：

| 维 | 含义 |
|---|---|
| 0–2 | 点自身 $x, y, z$（相对点云范围最小值） |
| 3 | `intensity`，输入没有该字段时为 0 |
| 4–6 | 该体素内全部点的均值 $\bar x, \bar y, \bar z$ |
| 7–8 | 相对体素中心的偏移 $x - c_x,\ y - c_y$ |

体素内不足 32 点时补 0。均值与偏移同时给，是为了让网络既知道「这一团点整体在哪」，也知道「每个点在团内
的哪一侧」——单给绝对坐标时，网络难以区分「稀疏的近处物体」与「稠密的远处物体」。

### 两段推理与散列

模型拆成两张图，中间由代码做散列：

| 段 | 输入 → 输出 | 作用 |
|---|---|---|
| `pts_voxel_encoder.onnx` | $(N, 32, 9) \to (N, 1, 32)$ | 每个体素独立编码成 32 维 |
| scatter | $(N,1,32) \to (1, 32, 480, 480)$ | 按 cell 索引写回伪图 |
| `pts_backbone_neck_head.onnx` | $(1,32,480,480) \to$ 六个头 | 主干 + 颈 + 检测头 |

六个头分别是 `heatmap`（$5 \times 480 \times 480$）、`reg`、`height`、`dim`、`rot`、`vel`。拆成两张图的
好处是编码器可以批量、主干只跑一次；代价是多一次显存往返。

### 解码

对每个格子先做类别竞争，再取几何量：

$$
p_c = \sigma\big(h_c\big), \qquad c^{*} = \arg\max_c\, p_c
$$

$\sigma$ 是 sigmoid（热图是 logit，不是概率）。$p_{c^{*}}$ 低于阈值就丢，否则按同一格子的回归量还原框：

$$
x = \Delta_x d\,(i_x + r_x) + x_{\min}, \qquad w = e^{d_0},\ l = e^{d_1},\ h = e^{d_2}
$$

$d$ 是 `downsample_factor`（base 变体为 1），$r_x$ 是 `reg` 头给出的亚格偏移。尺寸走指数而不是线性，
所以模型输出的是「相对尺度的对数」，几类车的长宽比差异天然被约束在正数域内。朝向用两通道回归再取角度：

$$
\psi = \operatorname{atan2}\big(s_\psi,\ c_\psi\big)
$$

两通道而不是直接回归角度，是为了避开 $\pm\pi$ 处的跳变。

### 两道门：距离分桶与朝向置信

同一个模型在近处与远处的可信度不同，所以阈值按距离分桶：

$$
\text{bucket} = \min\{\, k \mid \rho < L_k \,\}, \qquad \rho = \sqrt{x^2 + y^2}
$$

$L_k$ 是 `distance_bin_upper_limits`（缺省 50 / 90 / 121 / 200 m）。阈值表按 $[\text{桶}]\times[\text{类}]$
索引，本仓库配置是 20 个 0.35——4 桶 5 类，全部取同一个值。

第二道门看朝向的可信度：

$$
\lVert (s_\psi, c_\psi) \rVert < \tau_{\text{yaw}}[c] \;\Longrightarrow\; \text{丢弃}
$$

配置里前四类是 0.3、行人是 **0.0**。行人朝向本来就模糊，给非零门限会把大量行人框筛掉；车与自行车
朝向明确，门限才有意义。这一格是「按类差异化」最典型的例子。

### 圆心 NMS

解码后按分数降序，逐个判断是否与已保留的框圆心过近：

$$
(x - x')^2 + (y - y')^2 < d_{\text{nms}}^2 \;\Longrightarrow\; \text{抑制}
$$

$d_{\text{nms}}$ 缺省 0.5 m，判据是**严格小于**——恰好 0.5 m 时两个都保留。它只看平面圆心，不看尺寸与
朝向，所以「同一辆车被两条不同车道预测成两个框」这种情况会被它合并，而「两辆并排的自行车」如果
圆心间距小于 0.5 m 也会被并掉一个。

一处与常见实现不同：本实现直接遍历全部格子，**没有**对热图做邻域最大池化抑制，重复框完全交给圆心
NMS。两者不等价——池化在格子尺度（0.32 m）上压掉相邻峰，圆心 NMS 在 0.5 m 上压掉已解码的框，粒度更粗。
如果后续要与 Autoware 的上游实现逐帧对齐，需要先核对其 `postprocess_kernel.cu` 是否带这一步（**待确认**）；
本页描述的只是本仓库的行为。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  P0["/lidar/points"] --> P1["x/y/z FLOAT32；intensity 可选"]
  P1 --> V["体素化：CPU，480×480，每格 ≤32 点"]
  V --> E["编码器 ONNX (N,32,9) → (N,1,32)"]
  E --> S["scatter → (1,32,480,480)"]
  S --> H["头部 ONNX：heatmap / reg / height / dim / rot / vel"]
  H --> D["解码：sigmoid → 阈值<br/>距离桶 → 朝向门"]
  D --> NMS["圆心 NMS 0.5 m"]
  NMS --> O["/perception/center_point/detections<br/>…/frame：分段耗时<br/>…/preview：BEV 图，可关"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class P1,V,S,D,NMS process
  class P0,O data
  class E,H external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```


| 方向 | 项 | 说明 |
|---|---|---|
| 入 | 通道 | `/lidar/points`，`sensor_msgs/PointCloud2` |
| 入 | 字段 | 必须有 `x/y/z` 且为 FLOAT32；`intensity` 存在则用，否则填 0 |
| 出 | 检测 | `vision_msgs/Detection3DArray`，每个框带类别、分数、位置、尺寸、朝向、速度 |
| 出 | 帧信息 | `CenterPointFrame`：体素数、NMS 前候选数、`preprocess/encoder/head/postprocess` 四段耗时 |
| 出 | 预览 | BEV 图：点云 + 旋转框 + 耗时叠加，`preview_every_n` 控制抽帧 |

`CenterPointFrame` 的分段耗时是调优的主要依据：四段里哪一段占比最高，决定了该动预处理、模型还是后处理。

## 参数

全部在 `conf/center_point_detector.pb.txt`。表格里带「表」字样的字段有展开规则，写错会在 `Init()` 阶段
直接报错，而不是等到推理。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `encoder_path` / `head_path` | string，`models/base/*.onnx` | 两张图的位置 | 路径按工作目录解析，找不到即建会话失败 |
| `backend` / `execution_provider` | string，`onnx` / `cuda` | 推理后端与设备 | 无 GPU 时改 `cpu`，否则会话建不起来 |
| `class_names` | repeated string，5 类 | 输出类别顺序 | 数量必须等于热图通道数，否则类别整体错位 |
| `point_cloud_range` | repeated double，±76.8 / −4…6 | 点云范围 | 与模型训练范围不一致时，同一物体框会系统性偏移 |
| `voxel_size` | repeated double，0.32 / 0.32 / 10 | 体素边长 | 改了必须同步改模型变体与网格尺寸 |
| `max_voxel_size` | uint32，40000 | 单帧体素上限 | 点云更密时多的体素被丢弃 |
| `max_point_in_voxel` | uint32，32 | 每体素点数上限 | 调大要重导模型（编码器输入维度写死） |
| `downsample_factor` | uint32，1 | 网格与体素的比例 | base 变体为 1；换成 tiny 等变体要一起改 |
| `encoder_in_feature_size` | uint32，9 | 编码器输入特征维 | 必须与导出图一致 |
| `distance_bin_upper_limits` | repeated float，50 / 90 / 121 / 200 | 距离分桶上界，须升序 | 个数决定阈值表的行数 |
| `score_thresholds`（表） | repeated float，20 × 0.35 | 每桶每类的分数门限 | 写 5 个则每类一个、套用到所有桶；写别的个数直接报错 |
| `yaw_norm_thresholds`（表） | repeated float，0.3×4，行人 0.0 | 朝向置信门限 | 写 1 个则所有类共用；行人给非零会大量漏检 |
| `circle_nms_dist_threshold` | float，0.5 m | 圆心 NMS 半径 | 调大并掉并排目标，调小留下重复框 |
| `detections_topic` / `frame_topic` / `preview_topic` | string，`/perception/center_point/*` | 三个输出通道 | 下游按名订阅，改名要同步 |
| `frame_id` | string，`lidar` | 结果坐标系 | 与 TF 不一致时框画不到点上 |
| `publish_preview` / `preview_every_n` | bool / uint32，true / 1 | 预览开关与抽帧 | 高频下建议抽帧，BEV 绘制本身有开销 |

## 使用指南

模型文件不随仓库分发，`models/base/` 下要有两张 ONNX。构建时给出 ONNX Runtime 的位置：

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy \
  --cmake-args -DOnnxRuntime_ROOT=/workspace/autonomy/.deps/onnxruntime-gpu-cpp
```

运行要在 `share/autonomy/perception` 下，配置里的模型路径是相对它写的：

```bash
cd /workspace/autonomy/install/autonomy/share/autonomy/perception
LD_LIBRARY_PATH=/workspace/autonomy/.deps/onnxruntime-gpu-cpp/lib:$LD_LIBRARY_PATH \
  /workspace/autonomy/install/autonomy/bin/mainboard -d dag/center_point_detector.dag
```

没有激光可以用离线回放验证整条链路：

```bash
/workspace/autonomy/install/autonomy/bin/autonomy.perception_center_point_replay \
  --points center_point_detector/testdata/kitti_000000.bin \
  --encoder center_point_detector/models/base/pts_voxel_encoder.onnx \
  --head center_point_detector/models/base/pts_backbone_neck_head.onnx \
  --out /tmp/center_point_bev.png --provider cuda
```

一条命令跑完全部检查（同样要在 `share/autonomy/perception` 下）：`./center_point_detector/scripts/verify.sh`。

这里有个坑必须写在明面上：fixture 与模型路径按当前目录解析，在 build 目录直接跑会因为找不到 testdata
而**全部 skip，却仍然显示 PASSED**。看到「一次全绿、耗时近乎为零」时，先确认是不是在正确目录。

换模型变体（`tiny` / `short_range` / `sigma`）时，conf 里至少六处要一起改：`point_cloud_range`、`voxel_size`、
`downsample_factor`、`class_names`、`distance_bin_upper_limits`、两张阈值表。改完用
`scripts/make_fixture.py` 重新生成 fixture 并跑单测。

## 实测

KITTI 000000，115 384 点，RTX 4090 D，CUDA EP。单次采样，随负载浮动约 ±20%：

| 段 | 耗时 | 说明 |
|---|---|---|
| 预处理 | 3.1 ms | 体素化在 CPU |
| 编码器 | 8.6 ms | 7 132 个非空体素 |
| 头部 | 19.4 ms | 主干 + 颈 + 六头，单段最贵 |
| 后处理 | 5.8 ms | 解码 + 圆心 NMS |
| 合计 | 约 37 ms | 约 27 Hz |

同一帧的四段占比说明一件事：想再提速，先看头部。体素化只有 3 ms，把它挪到 GPU 收益有限。

检测结果（NMS 后 6 个框中分数最高的四个）：

| 类别 | 分数 | 位置 (m) | 尺寸 l×w×h (m) |
|---|---|---|---|
| CAR | 0.626 | 8.16, 13.64, −0.22 | 4.63 × 2.02 × 1.88 |
| CAR | 0.405 | −42.13, 34.37, −1.15 | 4.09 × 1.83 × 1.55 |
| CAR | 0.404 | −39.51, 34.44, −1.27 | 3.95 × 1.76 × 1.51 |
| PEDESTRIAN | 0.379 | −25.83, 25.40, −0.24 | 0.74 × 0.65 × 1.83 |

与 numpy 参考实现的一致性：体素特征逐元素最大误差 $7.5\times10^{-6}$；端到端 6 个框的坐标、尺寸、
朝向、分数与 Python 完全一致。同一帧在 CPU EP 与 CUDA EP 上各跑一遍，框完全相同，只有一处分数差
0.001——浮点累加顺序不同，说明形状处理与散列不依赖执行后端。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 组件起不来，报输出尺寸不匹配 | 两张图的版本不一致 | 编码器与头部必须同一变体 |
| 全帧无框 | 点云没有 `intensity` 且模型依赖它，或阈值过高 | 补字段，或先临时把阈值降到 0.2 验证链路 |
| 框整体前后颠倒 | 体素编号没做 x 轴翻转 | 核对 `cell = (grid_x-1-ix)*grid_y+iy` |
| 类别全错 | `class_names` 数量与热图通道数不符 | 5 类模型必须写 5 个名字 |
| 行人几乎全漏 | 行人那格 `yaw_norm_thresholds` 被设成非零 | 行人保持 0.0 |
| 并排目标少一个 | 圆心 NMS 0.5 m 把它们并了 | 调小 `circle_nms_dist_threshold` |
| 同一目标两个框 | 阈值过低，同一峰在相邻格子各解一个 | 提高分数阈值，或调大 NMS 半径 |
| 单测「全绿」但没测任何东西 | 在 build 目录跑，fixture 找不到而 skip | 到 `share/autonomy/perception` 下跑 |
| 改成 CPU 后极慢 | CPU EP 跑 480×480 主干 | 只用于验证数值一致性，不用于在线 |

## 小结

CenterPoint 把一帧点云压成 480×480 的伪图，用两张 ONNX 图分别编码体素与预测六个头，再按「sigmoid →
分数阈值 → 距离分桶 → 朝向置信」解码，最后用 0.5 m 的圆心 NMS 去重。三处最容易出错：体素编号的 x 轴
翻转、阈值表的展开规则、以及行人那一格必须为 0 的朝向门限。

## 延伸阅读

- 相机目标检测：[视觉检测](07_vision_detection.md)
- 检测结果怎么进代价地图：[障碍感知](08_obstacle_perception.md)
- 感知整体分工：[感知概览](01_overview.md)
- 跨帧身份维持：[目标跟踪](17_tracking.md)
