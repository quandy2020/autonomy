# 目标跟踪

跟踪在感知里不是一个模块，而是三条目标完全不同的路线。把它们混为一谈，就会出现「为什么跟踪没有输出
id」这类误判。

| 路线 | 输入 | 模型 | 产物 | 用途 |
|---|---|---|---|---|
| 2D 关联 | 检测框 + 时间戳 | 无，纯 C++ | 稳定的目标 id | 给上层「这是同一个人」 |
| UAST | 深度图 + 里程计（可选目标） | ONNX 双分支 + 多项式 | **控制指令** | 跟住一个目标并走过去 |
| MiniCPM-RobotTrack | RGB | DINOv3 + SigLIP + 0.5B 策略 | **速度指令** | 视觉语言驱动的跟随 |

第一条产出观测，后两条产出指令。把 UAST 或 MiniCPM 的输出接到规划器上不会正常工作——它们的产物已经是
底盘速度，再规划一次就是双重控制。

![UAST 的 15 个 primitive、球面解码与闭环](images/fig_uast_tracking.png)

这一页以 UAST 为主线：它有明确的数学结构，另两条只做接口与选型说明。图中横向步进 18°、纵向 20° 是由
FOV 与格数直接算出的，不是配置项。

## 问题与适用场景

| 需求 | 选哪条 | 理由 |
|---|---|---|
| 只需要跨帧身份 | 2D 关联 | 最轻，且不引入模型延迟 |
| 要在遮挡后重新找回目标 | UAST | 有占用栅格与搜索策略 |
| 要用自然语言描述目标（穿红衣的人） | MiniCPM | VLA 直接吃图像与文本 |
| 需要厘米级的三维跟随精度 | 都不适用 | 三条都不做精细伺服，需要额外的视觉伺服 |
| 没有深度相机 | 2D 关联或 MiniCPM | UAST 的主输入是深度图 |

## 2D 关联的算法

输入是 `Detection2DArray`，输出是同一帧的框加 `id`。算法只有一步：与本帧框比 IoU，够阈值且唯一
对上才沿用旧号。

$$
\mathrm{IoU}(a,b)=\frac{|a\cap b|}{|a|+|b|-|a\cap b|}
$$

前置有三道，缺一条就不做关联、本帧全部发新号：`frame_id` 与上一帧相同、帧间隔 $0<dt\le0.5$ s、
类别只留 `person`。类别过滤在关联之前，所以其它类别的框连号都不会分配。

![左：唯一匹配沿用旧号；右：两个框都够阈值时，旧号作废、两块都发新号](images/fig_assoc_rules.png)

| 判定 | 条件 | 结果 |
|---|---|---|
| 候选 | $\mathrm{IoU}\ge 0.3$ | 记为候选 |
| 唯一 | 候选数等于 1，且该旧框只被一个当前框选中 | 沿用旧 `id` |
| 多义 | 候选数大于 1，或旧框被多个当前框选中 | 全部发新号 |

歧义时故意丢弃旧号：没有运动模型与外观特征，强行配对会把两个目标并成一个。代价是遮挡后 `id`
会跳变，需要遮挡恢复就走 UAST 那条路线。

## UAST 的算法

### 候选方向格怎么来

跟踪被离散成固定的方向格。横向 $N_h$ 格、纵向 $N_v$ 格，每格的角宽由视场均分：

$$
\Delta\alpha = \frac{\text{FOV}_h}{N_h}, \qquad
\alpha_j = -\Delta\alpha\,\frac{N_h - 1}{2} + j\,\Delta\alpha
$$

纵向同理。缺省 $\text{FOV}_h = 90^\circ$、$N_h = 5$，于是 $\Delta\alpha = 18^\circ$，五格落在
$\{-36^\circ, -18^\circ, 0^\circ, 18^\circ, 36^\circ\}$；纵向 $60^\circ / 3 = 20^\circ$，三格是
$\{-20^\circ, 0^\circ, 20^\circ\}$。两者相乘得到 15 个方向，每个方向还带一个旋转矩阵，
供后面解释速度与加速度用。

### 网络的 9 维输出怎么变成终点

网络对每一格输出 9 个数，前三个经 tanh 落在 $(-1, 1)$，被缩放到**本格**的角度与距离：

$$
\Delta\psi = p_0 \cdot \Delta\alpha, \qquad
\Delta\theta = p_1 \cdot \Delta\beta, \qquad
r = (p_2 + 1)\,R_{\max}
$$

$R_{\max}$ 是 `radio_range`（缺省 5 m），所以 $r \in (0, 2R_{\max})$。终点的笛卡尔坐标是球坐标解码：

$$
x = r\cos\theta\cos\psi, \qquad y = r\cos\theta\sin\psi, \qquad z = r\sin\theta
$$

后六个分量按所在格的旋转矩阵展开成速度与加速度：

$$
\mathbf{v} = \mathbf{R}_{\text{cell}}\begin{bmatrix} p_3 v_{\max} \\ p_4 v_{\max} \\ p_5 v_{\max}\end{bmatrix}, \qquad
\mathbf{a} = \mathbf{R}_{\text{cell}}\begin{bmatrix} p_6 a_{\max} \\ p_7 a_{\max} \\ p_8 a_{\max}\end{bmatrix}
$$

关键是「相对」二字：预测不是绝对位姿，而是相对本格中心的偏移。这也是仿真到真机迁移时最容易出错的
地方——换了相机外参或 FOV 而没改 $\Delta\alpha$，所有终点会一起偏一个角度，看起来像「模型不准」。

### 选哪一格，怎么连成轨迹

每格还有一个分数（softplus 输出，恒正）。选择时按分数取优，但真正执行的是五次多项式：

$$
p(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + a_4 t^4 + a_5 t^5, \qquad t \in [0, t_f]
$$

六个系数由六个边界条件唯一确定：起点与终点的位置、速度、加速度各三个。选五次而不是三次，是因为
三次只能约束位置与速度，加速度在两端会跳变——对云台相机与底盘都不可接受。

朝向单独算：`CalculateYawTrack` 让机头尽量指向目标，并把角速度限在 0.3 rad/s。目标方向在速度方向里占
主导，所以「边后退边保持注视」是支持的。

### 目标丢了怎么办

目标位置来自跟踪点：目标是三维点时直接用；只给 mask 时取 mask 中心区域的深度中值反投影。观测进来先过
一个 6 维常速度卡尔曼滤波，用马氏距离平方做门控：

$$
d_M^2 = \nu^{\top} S^{-1} \nu > 9 \;\Longrightarrow\; \text{拒绝该观测}
$$

门限取 9 恰好是 $3\sigma$ 平方，超出说明这次测量跳得太远，多半是误匹配，宁可不更新。

连续丢失超过 `lost_timeout`（缺省 2 s）就进搜索模式：把最后已知位置写进 0.5 m 的二维占用栅格，按
「螺旋外扩 / 随机最远点 / 45° 步进」选下一个观察方向，半径上限 `search_radius`（缺省 25 m）。
搜索期间不输出跟踪控制，只输出转向与前进的观察动作。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["深度图 96×160"] --> C["预处理：缩放 + 反投影"]
  B["里程计 /odom"] --> C
  T["目标里程计（可选）"] --> D["目标 mask / 三维点"]
  C --> D
  D --> E["ONNX：depth + mask → 9 维 × 15"]
  E --> F["球面解码 + 分数"]
  F --> G["五次多项式 + yaw 规划"]
  G --> H["/uast/control/position_command 50 Hz"]
  D --> I["卡尔曼门控"]
  I --> J["占用栅格与搜索"]
  J --> E

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class T,D entry
  class A,C,F,G,H,I,J process
  class B data
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```


| 方向 | 通道 | 类型 | 说明 |
|---|---|---|---|
| 入 | `/camera/depth/image_rect_raw` | `Image` | 主输入；16UC1 时按 `depth_scale` 转米 |
| 入 | `/odom` | `Odometry` | 提供当前位姿，把目标换到车体坐标系 |
| 入（可选） | `target_topic` | `Odometry` | 外部给目标三维位置，省掉 mask 推断 |
| 出 | `/uast/control/position_command` | `UastControlCommand` | 50 Hz，位置 + 速度 + 加速度 + yaw |
| 出 | `/uast/debug/trajectory` | `UastTrajectory` | 最优轨迹采样点与 15 个 primitive 的终点/代价 |
| 出 | `/uast/debug/preview` | `Image` | depth/mask、primitive 扇面、占用栅格、代价面板 |
| 出 | `/uast/debug/occupancy` | `Image` | 二维占用栅格（搜索模式） |

排障时先看 `trajectory`：15 条 primitive 的代价分布能直接回答「是没找到目标」还是「找到了但选错方向」。

## 参数

UAST 的配置在 `conf/uast_tracker.pb.txt`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `camera.width/height` | uint32，160×96 | 网络输入分辨率 | 与模型不一致会报形状错误 |
| `camera.mask_width/height` | uint32，40×24 | 目标 mask 分辨率 | 与 depth 不同源时会错位 |
| `camera.fx/fy/cx/cy` | float，80/80/80/45 | 内参，反投影用 | 错了目标三维位置整体偏 |
| `camera.pitch_deg` | float，0.0 | 相机安装俯仰 | 与实机不符时距离估计系统性偏大或偏小 |
| `depth_scale` | float，0.001 | 16UC1 转米 | 只对 16UC1 生效；32FC1 输入请填 1 |
| `min_depth` / `max_depth` | float，0.04 / 20.0 | 有效深度范围 | 超范围的点被丢，近处目标会消失 |
| `velocity` / `vel_align` / `acc_align` | float，6.0 / 6.0 / 6.0 | 速度与加速度的归一化尺度 | 与训练不一致时终点偏 |
| `radio_range` | float，5.0 | 单格最远距离 $R_{\max}$ | 调大后远处更积极，learned 权重可能不匹配 |
| `horizon_num` / `vertical_num` | uint32，5 / 3 | 方向格数 | 改了必须重训或重新标定，权重按 15 格训练 |
| `horizon_fov_deg` / `vertical_fov_deg` | float，90 / 60 | 视场 | 决定 $\Delta\alpha$、$\Delta\beta$，改错全格偏移 |
| `target_radius` | float，0.3 m | 判定到达的半径 | 调小会在目标附近来回 |
| `lost_timeout` | float，2.0 s | 多久算丢失 | 调大在遮挡时继续按旧位置冲 |
| `enable_search` | bool，true | 丢失后是否搜索 | 关掉后丢失即任务失败 |
| `map_resolution` / `map_size` | float / int32，0.5 m / 200 格 | 占用栅格分辨率与边长 | 分辨率过粗则搜索点落在障碍里 |
| `search_radius` / `search_step_deg` | float，25 m / 45° | 搜索范围与转向步进 | 调大搜索覆盖广但耗时 |
| `control_rate_hz` | float，50 | 控制输出频率 | 与底盘期望不符会忽快忽慢 |
| `target_match_threshold` | float，0.5 | 模板匹配门限（可选分支） | 调低会匹配到相似物体 |

## 使用指南

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy --cmake-args -DBUILD_TEST=ON

cd install/autonomy/share/autonomy/perception
/workspace/autonomy/install/autonomy/bin/mainboard -d dag/uast_tracker.dag
```

没有实机时先跑合成走廊回放，确认 15 格扇面与控制量合理：

```bash
/workspace/autonomy/install/autonomy/bin/autonomy.perception_uast_replay \
  --model uast_tracker/models/uast_track.onnx --out /tmp/uast --mode track --frames 90
```

组件级冒烟会直接构造组件并喂 60 帧合成深度与里程计，输出一行
`smoke: processed=60 controls=339 trajectories=60 previews=30`。

## MiniCPM 与 2D 关联

MiniCPM-RobotTrack 有两条互斥的路径，由「`server_url` 是否为空」决定：

| 模式 | 触发条件 | 特点 |
|---|---|---|
| native | `server_url` 为空且 `policy_onnx` 非空 | 进程内跑 DINOv3 + SigLIP + 0.5B 策略，无网络依赖 |
| http | `server_url` 非空 | 客户端调官方 `/eval_dual` 服务，本机只做编解码 |

native 的管线是「RGB 384×384 → DINOv3 patch 576×384 → SigLIP patch 576×1152（27×27 池化到 24×24）→
拼接 576×1536 → 4 个粗 token + 64 个细 token → 31 帧历史 + 文本 → 8 个 `[x, y, yaw]` → 速度」。
它的产物是 waypoint 序列，不是目标位置；要判断「跟的是不是对的人」，得看它自己的调试输出。

2D 关联在[视觉检测](07_vision_detection.md)里已写明复用条件：任务为 `TASK_TRACK`、引擎指针相同、
输出名一致、输入尺寸相同，四条同时满足才复用本帧检测，否则单独推理一次；相邻输入间隔超过 0.5 s 时
分配新 id。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 控制输出一直在转圈 | 目标没锁住，处于搜索模式 | 看 `occupancy` 调试图确认最后已知位置 |
| 目标位置整体偏一个角度 | FOV 或相机 pitch 与实际不符 | 按实机标定改 `camera` 块与 FOV |
| 深度近处目标消失 | `min_depth` 设得比实际最小距离大 | 降到 0.04 或按相机规格设 |
| 跟踪忽前忽后 | 到达半径 `target_radius` 太小 | 加大到 0.5 m 量级 |
| 遮挡后冲过头 | `lost_timeout` 太长 | 缩到 1 s 左右 |
| 卡尔曼拒绝所有观测 | 门限附近抖动，或目标真在瞬移 | 看是否伴随 id 跳变；必要时放宽门控 |
| MiniCPM 启动即失败 | native 模式缺 `policy_onnx` 或 `server_url` 两者都空 | 二选一配齐 |
| 三条路线同时开，底盘被抢 | 都直接写控制 | 只启用一条，其余关掉 |

## 小结

跟踪先分清「要身份」还是要「要动作」。要身份用 2D 关联，它只有 IoU 唯一匹配，遮挡后会换号。
要动作才用 UAST 或 MiniCPM，且只启用一条。UAST 的结构是「15 格方向 + 9 维相对预测 + 球面解码 +
五次多项式 + 卡尔曼门控 + 丢失搜索」，方向格的角宽由 FOV 除以格数得出，改相机就要一起改。

## 延伸阅读

- 检测端怎么给目标：[激光 3D 检测（CenterPoint）](16_lidar_centerpoint.md)
- 视觉检测与复用条件：[视觉检测](07_vision_detection.md)
- 跟随任务怎么编排：[跟随](11_follow.md)

接下来读：[感知综述](18_survey.md)。
