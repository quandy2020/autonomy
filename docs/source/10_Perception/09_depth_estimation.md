# 深度细化

RGB-D 相机给的是稀疏、带噪的深度，直接拿去建图会出现成片的空洞与飞点。深度细化把 RGB 与原始深度
一起送进一个 DINOv2-RGBD 编码器，输出稠密、保持真实米制的深度图与置信掩码。

实现在 `autonomy/perception/depth_estimation/`，上游是 LingBot-Depth（ECCV 2026，Apache-2.0）。它是
**细化**而不是**估计**：输入必须有原始深度，不能只给一张 RGB 图。

![两路输入、letterbox、整网单文件推理、按距离分档的误差](images/fig_depth_estimation.png)

上面一排是链路：两路输入各自进来，合并成一张 640×480 画布，走一次整网推理，再按记录的位置裁回原
分辨率。右上是稀疏补全的误差分档，下面两处是实测数字与两档 token 的取舍。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| RealSense、奥比中光等结构光/ToF 的深度补洞 | 首选 | 原始深度作为先验，模型只补缺失与去噪 |
| 线扫激光只保留少量行的补全 | 可用 | 1.1% 稀疏时覆盖 99.3%，中位误差 3.4 cm |
| 只有单目 RGB、没有任何深度 | 不适用 | 输入契约要求 `raw_depth`，缺一路不处理 |
| 4 m 以外的精确测距 | 谨慎 | 4 m 外误差快速上升，5 m 外已不能当测距 |
| 过曝、无纹理的门口与窗边 | 不适用 | 这类区域的预测会系统性偏大 |

## 数学原理

三段变换决定输出与输入的对应关系：把源图放进固定画布的 letterbox、像素级有效性判据、
预览色带的归一化。三者都能写成闭式，参数都在配置里。

letterbox：源尺寸 $(w,h)$、画布 $(W,H)$ 时，缩放比与偏移为

$$
s=\min\Bigl(\frac{W}{w},\ \frac{H}{h}\Bigr),\qquad
W'=\operatorname{round}(s\,w),\qquad H'=\operatorname{round}(s\,h)
$$

$$
o_x=\Bigl\lfloor\frac{W-W'}{2}\Bigr\rfloor,\qquad o_y=\Bigl\lfloor\frac{H-H'}{2}\Bigr\rfloor
$$

画布坐标 $u'$ 与源坐标 $u$ 互为

$$
u'=s\,u+o_x,\qquad u=\frac{u'-o_x}{s}
$$

`RestoreDepth` 不重算 $s$：它按记录下来的 $o_x,o_y,W',H'$ 裁 ROI，再从 $(W',H')$ 缩回 $(w,h)$。
工程意义是缩放比只算一次，预处理与后处理的四舍五入不会错开一个像素——重算一次就得保证两次
`lround` 落在同一个整数上，而这一点没有测试兜底。

有效性判据是三个条件的合取，$\tau$ 为 `mask_threshold`：

$$
\text{valid}(u,v)=\bigl[m(u,v)>\tau\bigr]\ \wedge\ \bigl[|d(u,v)|<\infty\bigr]\ \wedge\ \bigl[d(u,v)>0\bigr]
$$

不满足的像素写入 0，因此下游只需判一个值，不必分别处理 NaN、Inf 与负深度。

预览色带把深度线性压到 0–255 再套 TURBO：

$$
g=255\cdot\operatorname{clamp}\!\Bigl(\frac{d-d_{\min}}{\max(10^{-3},\ d_{\max}-d_{\min})},\ 0,\ 1\Bigr)
$$

$d_{\max}$ 只影响对比度，不改 `depth` 通道。把 `max_depth` 从 6 调到 3 会让 3 m 外的像素饱和成
同一种颜色，看起来像「精度变差」，输出数值其实没动。

两档 token 预算对应的是 patch 网格，不是网络宽度。网格为 $n_r\times n_c$ 时 token 数为
$n_r n_c + 1$（含一个 cls token），$35\times46=1610$ 与 $52\times69=3588$ 正好对上；权重不变，
所以两档的 ONNX 体积相同。

## 算法

### 两路输入与画布对齐

组件是两个 reader 的模板实例 `Component<Image, Image>`，**第一个是 RGB、第二个是原始深度**，顺序在
DAG 里写死。深度有两种编码，处理方式不同：

| 编码 | 处理 |
|---|---|
| `16UC1` | 按 `depth_scale` 换算成米（毫米填 1000） |
| `32FC1` | 已是米，直接用 |

`16UC1` 忘记配 `depth_scale` 会让整张图小一千倍，而预览图看起来「仍然有形状」——这是这一层最常见的
错误。

两路尺寸不一致时，原始深度按**最近邻**缩放到 RGB 尺寸（不是双线性）：深度是测量值，插值会在物体边缘
造出不存在的中间深度。

### letterbox 与裁回

网络画布固定 640×480，宽高比在导出时固化。C++ 侧按同样规则等比缩放并居中补零，把缩放比与偏移记进
`LetterboxInfo`；推理后按这份记录裁 ROI，再缩回原分辨率。逆变换就是把画布坐标减去偏移再除以缩放比：
源码里 `RestoreDepth` 直接用 `LetterboxInfo` 的 `offset_x / offset_y / new_width / new_height`
裁矩形，不重算缩放。

裁切时深度用双线性、掩码用最近邻。掩码是二值的，双线性会在边界造出 0 与 1 之间的中间值，阈值一卡
就会出现一圈毛刺。

### 一张图里的三件事

导出的图是整网单文件，输入输出固定：

| 张量 | 形状 | 含义 |
|---|---|---|
| `image` | `(1, 3, 480, 640)` | RGB，取值 0–1 |
| `depth` | `(1, 480, 640)` | 原始深度，米；0 / inf / nan 表示无效 |
| `depth_out` | `(1, 1, 480, 640)` | 细化后的深度，米 |
| `mask_out` | `(1, 1, 480, 640)` | 置信度，大于 0.5 保留 |

三件事都在图内完成：深度先进 log 域再编码、输出前 `exp` 回米；无效深度对应的 token 用**加性 key mask**
压掉；解码器出稠密深度与置信度。

为什么要换成 key mask：上游推理默认用 xFormers 的变长注意力，把没有有效测量的深度 patch 直接丢掉，
序列长度逐帧变化，trace 不成静态图。改成「把无效 token 的 key 置为负无穷」之后，图像与 cls token 的
注意力权重完全相同，序列长度固定，可以导出、也可以跨帧复用。实测这条路径与上游丢 token 路径**逐位
相同**（差 `0.000e+00`）。

### 有效性与输出

判据是三个条件的合取：掩码大于 `mask_threshold`（缺省 0.5）、数值有限、读数大于 0。三者全满足才
保留细化值，否则一律写 0。下游因此可以把「0」当作唯一失效标记，不需要再判 NaN。

预览图是把原 RGB、原始深度、细化深度并排拼起来，深度两栏用 TURBO 色带，按 `min_depth` 与
`max_depth` 夹紧后映射到 0–255，无效像素涂黑。色带只影响观感，不影响输出数值——但改 `max_depth` 会让
预览的对比度变，容易误判为「细化效果变了」。

### 两档 token 预算

patch 网格不是固定的，导出时可以选预算：

| 档 | token | 网格 | 推理 | 有效像素 |
|---|---|---|---|---|
| 缺省 | 1610 | 35 × 46 | 192 ms | 99.7% |
| 质量 | 3588 | 52 × 69 | 704 ms | 98.8% |

两档的 ONNX 体积相同（1.29 GB），因为预算只改 patch 网格，不改权重。缺省档把耗时压到四分之一，有效
像素反而略高——这一点值得注意：**token 多不等于覆盖好**，稠密输入下两者接近，收益主要在细节保真，
不在填补率。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 200}}}%%
flowchart TD
  A["/perception/depth_estimation/rgb"] --> C["letterbox 640×480<br/>与居中补零"]
  B["/perception/depth_estimation/raw_depth"] --> C
  C --> D["整网 ONNX：键掩码<br/>与深度 log 域"]
  D --> E["按 ROI 裁回，mask 大于 0.5"]
  E --> F["/depth 32FC1"]
  E --> G["/mask mono8"]
  E --> H["/preview bgr8"]
  E --> I["/frame：分段耗时、稀疏率、有效率"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,C,B,E,F,G,H process
  class I data
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```


| 方向 | 通道 | 类型 | 说明 |
|---|---|---|---|
| 入 | `/perception/depth_estimation/rgb` | `Image` | `bgr8` 或 `rgb8` |
| 入 | `/perception/depth_estimation/raw_depth` | `Image` | `16UC1`（毫米）或 `32FC1`（米） |
| 出 | `/perception/depth_estimation/depth` | `Image` | `32FC1`，米；掩码外为 0 |
| 出 | `/perception/depth_estimation/mask` | `Image` | `mono8`，0 / 255 |
| 出 | `/perception/depth_estimation/preview` | `Image` | `bgr8`，RGB、原始深度、细化深度三栏 |
| 出 | `/perception/depth_estimation/frame` | `DepthEstimationFrame` | 分段耗时、稀疏率、细化后有效率、深度范围 |

`frame` 里的两个比例是判断输入质量的入口：**稀疏率**（输入有多少像素本来就无效）与**细化后有效率**。
前者高说明相机在暗处或反光面失效，后者低说明模型也没把握——两者要一起看。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `model_path` | string，`models/lingbot_depth_vitl14_640x480_t1610.onnx` | 图路径，按工作目录解析 | 找不到时组件初始化失败 |
| `execution_provider` | string，`cuda` | 执行设备 | 无 GPU 时回退 CPU，单帧要数秒 |
| `input_width` / `input_height` | uint32，640 / 480 | 必须是导出分辨率 | 与图不一致会报形状错误 |
| `num_tokens` | uint32，1610 | **仅记录用**，真实预算固化在图内 | 改它不会变速度，必须换图 |
| `depth_scale` | float，1000.0 | 整型深度转米 | `32FC1` 输入时不要用 1000 |
| `min_depth` / `max_depth` | float，0.1 / 6.0 | 有效范围与色带上限 | 只影响有效性与配色，不改模型输出 |
| `mask_threshold` | float，0.5 | 掩码二值化阈值 | 调高掩码收缩，调低混入低置信预测 |
| `frame_id` | string，`camera` | 结果坐标系 | 与 TF 不一致时投不进地图 |
| `publish_mask` / `publish_preview` | bool，true | 是否发掩码与预览 | 关掉后对应通道不存在 |
| `preview_every_n` | uint32，1 | 预览抽帧 | 高频下建议抽帧，拼接三栏有开销 |

`num_tokens` 是纯粹的记录字段：它不参与任何计算，改它只会让配置文件与图不一致，造成「以为换了档位
但速度没变」的错觉。真正的换档要重导 ONNX 并同步 `model_path`。

## 使用指南

构建时给出 ONNX Runtime 的位置：

```bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy --cmake-args -DOnnxRuntime_ROOT=/workspace/autonomy/.deps/onnxruntime-gpu-cpp
```

运行要在 `share/autonomy/perception` 下，配置里的模型路径相对它写：

```bash
cd /workspace/autonomy/install/autonomy/share/autonomy/perception
/workspace/autonomy/install/autonomy/bin/mainboard -d dag/depth_estimator.dag
```

没有相机时先离线跑一遍：

```bash
/workspace/autonomy/build/autonomy/bin/autonomy.perception_depth_replay \
  --rgb depth_estimation/testdata/rgb.png \
  --depth depth_estimation/testdata/raw_depth.png \
  --model depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx \
  --out /tmp/depth_refined.png --preview /tmp/depth_comparison.png
```

一条命令跑完全部检查：`./depth_estimation/scripts/verify.sh`（同样要在
`share/autonomy/perception` 下）。它依次跑单测、离线回放、组件冒烟、mainboard 与 DAG 链路；设
`EVAL_PYTHON` 还会多跑一遍 5% 稀疏补全评分。

模型 1.28 GB，不随源码提交。CMake 用 `install(... OPTIONAL)` 安装它，**没导出时构建不会失败**，
只是运行时缺文件——所以「编译通过」不能作为模型就绪的证据。

## 精度与边界

把同一张图的原始深度抽稀到 5% / 1%，以及模拟线扫「每 32 行取 1 行」，只在**输入缺失的像素**上
统计误差：

先看覆盖率——它决定这张图有没有资格谈误差：

| 输入 | 缺失像素 | 细化覆盖 |
|---|---|---|
| 5% 随机 | 94.5% | 99.5% |
| 1% 随机 | 98.5% | 100.0% |
| 线扫 1.1% | 98.4% | 99.3% |

再看同一批像素上的误差：

| 输入 | MAE | 中位误差 | p90 | 小于 5 cm |
|---|---|---|---|
| 5% 随机 | 10.33 cm | 1.84 cm | 15.63 cm | 78.8% |
| 1% 随机 | 7.88 cm | 2.53 cm | 16.26 cm | 76.7% |
| 线扫 1.1% | 12.40 cm | 3.39 cm | 19.21 cm | 67.3% |

同一张图上「全部填成稀疏中位数 2.05 m」的基线是 MAE 85.31 cm；细化把它降到 10.33 cm，约十分之一。

误差按真值深度分档（5% 随机输入）：

| 真值深度 | 占比 | MAE | 中位误差 |
|---|---|---|---|
| 1–2 m | 47.2% | 1.53 cm | 1.32 cm |
| 2–3 m | 29.9% | 2.43 cm | 1.91 cm |
| 3–4 m | 10.3% | 9.84 cm | 7.25 cm |
| 4–5 m | 6.9% | 26.85 cm | 15.91 cm |
| 大于 5 m | 5.5% | 110.12 cm | 54.27 cm |

三条可以拿去做判断的结论：4 m 以内是厘米级（MAE 1.5–2.4 cm），这一段可以用于避障；4 m 以外迅速恶化，
5 m 外已不能当测距；超过 5 m 的像素只占 5.5%，却贡献了绝大部分 RMSE——去掉最差 1% 后 RMSE 从
51 cm 降到 15.7 cm。

最大的一簇错误集中在走廊尽头的过曝门口：真值约 5.7 m，模型给 6.4 m，图上顶部 20% 的行占了 85% 的
错误像素。无纹理加高光，这类区域不能当可用测距。

与上游的一致性（同图逐像素）：掩码路径与丢 token 路径差 `0.000e+00`；ONNX Runtime 对 PyTorch 的
平均差 `6.4e-05 m`、p99 `2.8e-04 m`、最大 `9.6e-03 m`（出现在 0.2 m 深度跳变的边缘像素）。

## 适用边界

细化会把空洞填上，但「填上了」不等于「填对了」。下游按 4 m 以内使用更稳妥；需要全距离可信的避障时，
应该把激光与深度做冗余，或者在策略上把远处当未知。另外它是**细化**，输入没有深度就直接不处理——
不能当单目深度估计用。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 组件起来但不出帧 | 只给了一路输入，`Proc` 判空返回 | 查两个 reader 通道是否都有频率 |
| 深度值小一千倍 | `16UC1` 输入但 `depth_scale` 没配 | 填 1000 |
| 深度值大一倍 | `32FC1` 输入却按毫米除了 1000 | 米制输入时把 `depth_scale` 设为 1 |
| 推理要好几秒 | 没有 CUDA，回退到 CPU | 确认 ONNX Runtime 带 CUDA EP 与驱动 |
| 改了 `num_tokens` 速度没变 | 它只是记录字段 | 重导 ONNX 并改 `model_path` |
| 掩码边界一圈毛刺 | 裁切时掩码用了双线性 | 掩码必须最近邻 |
| 输出大面积 0 | `mask_threshold` 过高，或场景本身在暗处失效 | 先看 `frame` 里的稀疏率 |
| 预览对比度突变 | 改了 `max_depth` | 它只影响色带映射 |
| 编译通过但运行时缺模型 | `install(... OPTIONAL)` 不报错 | 手工确认 `models/` 下有那个 1.29 GB 文件 |
| 远处障碍被当成近处 | 5 m 外系统性偏差 | 按 4 m 以内可信来设计策略 |

## 小结

深度细化是「RGB 加稀疏深度到稠密米制深度」的一条链：两路输入按先后顺序进组件，等比缩放并居中补零到
640×480，走一次整网 ONNX（无效深度用加性 key mask 压掉，深度在 log 域处理），再按记录的位置裁回原
分辨率，掩码大于 0.5 且数值有限为正才保留。两档 token 换取 192 ms 与 704 ms，精度分水岭在 4 m：以内
厘米级、以外不可当测距。

## 延伸阅读

- 预处理的同一套 letterbox：[传感器管线](06_sensor_pipeline.md)
- 深度怎么变成障碍：[障碍感知](08_obstacle_perception.md)
- 冻结的 DeFM 特征提取：[冻结 DeFM 深度特征](14_defm_depth_features.md)
- 感知整体分工：[感知概览](01_overview.md)

接下来读：[感知基础任务](10_base.md)。
