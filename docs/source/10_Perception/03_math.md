# 数学原理

感知中反复出现四个数学环节：预处理变换、卷积感受野、非极大值抑制、单目深度到点云投影。
看懂它们，能解释大部分「结果看起来不对」的现象。

![四个环节与四类不报错的误差](images/fig_perception_math.png)

四格依次对应预处理、感受野、抑制、反投影。每格底部的灰字是症状：中心准而边缘系统性偏移、
大目标稳而小目标漏、同一目标出两个框、点云随距离整体伸缩。四类现象都有正常输出，也都不抛
异常。

## 符号

| 符号 | 含义 |
|---|---|
| $W, H$ | 原图宽高 |
| $w, h$ | 网络输入宽高 |
| $s$ | 缩放比 |
| $\mathbf{K}$ | 相机内参矩阵 |
| $d$ | 深度值 |
| $Z$ | 相机系轴向距离 |

## 预处理：letterbox

保持长宽比的缩放与填充：

$$
s = \min\left(\frac{w}{W}, \frac{h}{H}\right), \qquad
x' = s x + p_x, \; y' = s y + p_y
$$

还原时必须用同一组 $(s, p_x, p_y)$ 逆变换。用「简单缩放」代替，框的位置会在边缘处系统性
偏移，中心看起来正常，这是最难发现的一类错误。

误差可以量化。若用 $s_x=w/W$ 统一缩放两轴，纵向的真实缩放是 $s_y=h/H$，则图像上下边缘的
模型坐标偏差为

$$
\Delta y_{\max}=\frac{H}{2}\lvert s_y-s_x\rvert
$$

以 1280×720 输入 640×640 为例：$s_x=0.5$、$s_y=0.889$，$\Delta y_{\max}=140$ 像素；换算回原图是
280 像素。中心附近偏差接近 0，越靠边越糟——这正是「中间看着准、边缘框全偏」的来源。

| 原图 | 网络输入 | 简单缩放的最大纵向偏差（原图像素） |
|---|---|---|
| 1280×720 | 640×640 | 280 |
| 1920×1080 | 640×640 | 420 |
| 640×480 | 640×640 | 80 |


代码里这组参数在 `TransformMeta` 中，字段名是 `scale_gain`、`padding_left/top`：

```cpp
#include <opencv2/core.hpp>
#include "autonomy/perception/yolo_detector/inference/image_input.hpp"

// result 由 RunImageInference 填充，meta 与本次预处理一一对应
const auto& m = result.meta;
const double x_src = (x_model - m.padding_left) / m.scale_gain;
const double y_src = (y_model - m.padding_top) / m.scale_gain;

// 有效内容区；填充区内的结果直接丢弃
const cv::Rect content =
    autonomy::perception::base::LetterboxContent(m);
```

## 卷积感受野

第 $l$ 层的理论感受野：

$$
r_l = r_{l-1} + (k_l - 1) \prod_{i=1}^{l-1} s_i
$$

感受野决定「一个输出点能看到多大范围」。输入尺寸小于训练尺寸时，等效感受野变小，小目标
检出率下降；大于训练尺寸时，计算量按面积增长。

## 非极大值抑制

按置信度排序，逐个保留与已保留框交并比低于阈值的框：

$$
\mathrm{IoU}(A, B) = \frac{|A \cap B|}{|A \cup B|}
$$

阈值偏高会保留重复框，偏低会误删相邻目标。密集场景（货架、人群）应适当提高阈值。

## 单目深度到点云

像素 $(u, v)$ 与深度 $d$ 反投影：

$$
X = \frac{(u - c_x) d}{f_x}, \qquad
Y = \frac{(v - c_y) d}{f_y}, \qquad
Z = d
$$

内参错误会让点云整体伸缩：焦距偏大，点云被压缩；主点偏移，点云整体平移。两者都不会
报错，只会让障碍看起来「位置不对」。

## 参数

上面四个环节各自对应一组开关，全部写在 `autonomy/perception/yolo_detector/conf/yolo_detector.pb.txt`：
engine 级四个字段管全局，`models` 里每个任务头另有自己的输入尺寸。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `input_width`、`input_height` | 640×640（engine 级） | letterbox 的目标尺寸 | 与原图比例差太多时等效感受野变小，小目标漏检 |
| `confidence_threshold` | 0.25 | 低于该分的框先丢，不进 NMS | 调高漏检，调低误检 |
| `nms_iou_threshold` | 0.7 | NMS 的 IoU 门限 | 偏高保留重复框，偏低误删相邻目标 |
| `max_detections` | 100 | 单帧最多保留的框数 | 密集场景里靠后的目标被截断 |
| 各模型的 `input_width`、`input_height` | detect、segment、pose 为 640；classify 为 224；obb 与 cityscapes 为 1024；depth 为 768 | 每个任务头自己的输入尺寸 | 与模型实际输入不一致时推理报错或结果错位 |

engine 级的尺寸与每个模型的尺寸是两套：前者决定预处理时的 letterbox 目标，后者决定该模型自己的张量形状。
只改一个会出现「图送进去了但框整体偏」或「推理直接报形状不匹配」。

## 数据流与接口

四个公式分别落在链路的不同位置，串起来就是一次推理：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["原图"] --> B["letterbox：缩放 + 补边"]
  B --> C["网络：感受野决定最小可检目标"]
  C --> D["解码出框与分数"]
  D --> E["NMS 去重"]
  E --> F["还原到原图坐标"]
  F --> G["单目深度反投影（可选）"]
  G --> H["点云"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C entry
  class A,B,D,E,G,H process
  class F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 用到的公式 |
|---|---|---|
| 原图 | 宽高与像素 | letterbox、坐标还原 |
| 网络结构 | 层数、卷积核、步长 | 感受野 |
| 候选框 | 坐标与分数 | NMS |
| 深度图与内参 | 轴向深度、焦距与主点 | 反投影 |

| 输出 | 内容 | 说明 |
|---|---|---|
| 检测框 | 原图坐标 | 还原后再交给下游 |
| 点云 | 相机系三维点 | 是否转世界系由调用方决定 |

## 使用指南

四个公式各自对应一个可调项，按失效现象反查最快：

| 现象 | 先查 | 依据 |
|---|---|---|
| 小目标整批漏检 | 感受野 | 目标像素小于末层感受野时无法被激活 |
| 同一物体多个框 | NMS 的 IoU 阈值 | 阈值过高时重叠框不去重 |
| 框位置整体偏移 | 补边量 | 用错 `padding_left/top` |
| 框大小整体缩放 | 缩放比 | 用错 `scale_gain` |
| 点云尺度不对 | 深度单位 | 16 位深度需要乘尺度 |

每一条都只影响一个环节，改一处就该复测对应的那一项，而不是整体重训。

## 数值示例

以 1280×720 原图、640×480 输入为例：

| 量 | 值 | 说明 |
|---|---|---|
| 缩放比 | 0.5 | 取宽高比更小者 |
| 纵向填充 | 0 像素 | 比例已匹配 |
| 还原误差 | 小于 1 像素 | 用同一组参数时 |

换成 1920×1080 输入同一模型：缩放比 0.333，纵向填充 60 像素。还原时若不减去 `offset_y`，
原图坐标的 $y$ 会偏大 $60/0.333\approx180$ 像素，框整体下移；横向 `offset_x` 为 0 不受影响，
于是看起来像「只有纵向不稳」。

## 失效条件

| 条件 | 后果 |
|---|---|
| 预处理与还原不一致 | 框系统性偏移 |
| 内参与实际镜头不符 | 点云伸缩或平移 |
| 深度比例错误 | 点云尺度错 |
| 输入尺寸与训练差异大 | 精度下降 |
| 时间戳不同步 | 点云与位姿错位 |

五条都不会抛异常，只会让结果「看起来差不多但不对」。因此验证时要对照已知尺寸的物体，
而不是只看有没有输出。

## 小结

四个环节对应四类误差：预处理误差让框偏移，感受野变化让精度下降，抑制阈值让框重复或
丢失，内参与比例让点云伸缩。四类误差都不报错，只能靠对照验证发现。

## 延伸阅读

- 预处理实现：[传感器管线](06_sensor_pipeline.md)
- 推理与后处理：[视觉检测](07_vision_detection.md)
- 点云接入：[障碍感知](08_obstacle_perception.md)

接下来读：[使用指南](04_usage.md)。
