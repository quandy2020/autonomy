# 传感器管线

感知的输入质量决定输出上限。图像与点云从设备到算法之间经过**六个节点、五段交接**；四类最常见的
失真就长在这五段交接里，而且全都不报错。

![六个节点、五段交接与四类失真](images/fig_sensor_pipeline.png)

上半是链路本身，下半是被箭头指出的四处断点：每处都对应一个具体字段，而不是「配错了」这种含糊
说法。图里没写「五步」——原文的分段其实是六个节点，容易数错，这里按节点数说。

## 链路

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  D["设备"] --> DR["驱动"]
  DR --> TS["时间戳"]
  TS --> F["坐标系"]
  F --> SZ["格式尺寸"]
  SZ --> ALG["算法"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D,TS,SZ,ALG process
  class F data
  class DR external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

前三段由驱动与标定决定，后两段由感知组件决定。问题几乎都出在交接处：驱动打的戳、标定给的外参、
组件声明的编码。

## 时间戳

| 来源 | 含义 | 风险 |
|---|---|---|
| 采集时刻 | 曝光开始 / 扫描开始 | 最准确，必须用它 |
| 驱动接收时刻 | 数据到驱动进程 | 含传输延迟 |
| 处理时刻 | 算法拿到那一刻 | 含排队延迟 |

用后两者代替采集时刻，会让图像与位姿错位。10 ms 偏差在 1 m/s 下是 1 cm；但转向时角速度会把它
放大——0.5 rad/s 下 10 ms 就是 0.29°，在 5 m 远处是 2.5 cm 的横向错位。

跨进程传输时，autolink 的 RTPS 通道会在消息体前加一个 **24 字节**前缀：

| 偏移 | 字段 |
|---|---|
| 0–7 | `sender_id`（8 字节） |
| 8–15 | `spare_id`（8 字节） |
| 16–23 | `seq_num`（小端 8 字节） |

这个前缀里**没有时间戳**：时间在 protobuf 的 `header.stamp` 里。所以解析时必须先跳过 24 字节再
反序列化，把前缀当成消息体开头会得到「字段全乱」而不是报错。

## 坐标系

| 帧 | 含义 | 常见错误 |
|---|---|---|
| 光心帧 | 相机光学坐标系（z 朝前） | 与机体帧混用 |
| 机体帧 | `base_link` | 未按安装位姿变换 |
| 世界帧 | `map` | 直接用像素坐标 |

检测结果写在光心帧里，投影到地图要经过两段变换：光心 → 机体 → 世界。跳过第一段，点云会整体
偏移一个安装位移；跳过第二段，点云在机器人移动时不会跟着动。

两者都不报错。判断方法是把机器人原地转一圈：如果点云跟着转，说明用的是相对帧；如果不转，说明
变换缺了。

## 格式与尺寸

`Image` 有七个字段，其中三个决定怎么解字节：

| 字段 | 类型 | 说明 |
|---|---|---|
| `header` | `Header` | 时间与坐标系 |
| `height` / `width` | `uint32` | 行数 / 列数 |
| `encoding` | `string` | `bgr8`、`rgb8`、`mono8`、`16UC1` 等 |
| `is_bigendian` | `bool` | 字节序 |
| `step` | `uint32` | **每行字节数**，不是 `width × 通道数` |
| `data` | `bytes` | 原始字节 |

`step` 是最容易算错的一个。多数相机的行尾没有填充，`step == width × channels`；但一旦有行填充
（某些驱动会对齐到 4 或 8 字节），按 `width` 遍历就会每行错位一点，图像表现为斜切。

深度图还多一层：`16UC1` 的单位通常是毫米，转成米要除 1000。这一步漏了，深度值会是实际的一千倍。

## 数学原理

图像进入网络之前要过三道变换：等比缩放、居中补零、通道与量纲。`depth_preprocess.cpp` 里的
`Letterbox` 是这三道的唯一实现，检测与深度共用同一套：

$$
s = \min\left(\frac{w}{W},\ \frac{h}{H}\right), \qquad
w' = \mathrm{round}(sW), \quad h' = \mathrm{round}(sH)
$$

$$
o_x = \left\lfloor\frac{w - w'}{2}\right\rfloor, \qquad
o_y = \left\lfloor\frac{h - h'}{2}\right\rfloor
$$

$W,H$ 是原图尺寸，$w,h$ 是网络输入尺寸，$s$ 取两者比值中较小的那个，因此缩放后两边都不会超出画布。
缩放用双线性插值，画布先用零填满再把结果贴到 $(o_x, o_y)$，所以补的是黑边、且上下左右对称。

逆变换必须用**同一组** $(s, o_x, o_y)$：

$$
x = \frac{x' - o_x}{s}, \qquad y = \frac{y' - o_y}{s}
$$

`depth_postprocess.cpp` 就是这么做的：它不重新算缩放，而是从 `LetterboxInfo` 里取出
`offset_x`、`offset_y`、`new_width`、`new_height` 直接裁出 ROI。少减一个 `o_y` 的症状是
「中心准、整体下移」，而不是报错。

**数值示例。** 1280×720 原图送进 640×640：

| 量 | 值 |
|---|---|
| $s$ | $\min(0.5,\ 0.889) = 0.5$ |
| 缩放后 | 640×360 |
| $o_x$ | 0 |
| $o_y$ | 140 |
| 合计黑边 | 上下各 140 像素，占总高 43.75% |

43.75% 的黑边意味着一半的网络容量花在「看黑边」上。这是宽高比失配的代价：送 640×384 一类的
等比尺寸，黑边会降到几乎为零，但模型必须用对应尺寸导出。

**通道与量纲。** 缩放之后还有两步固定操作：BGR 转 RGB，再除以 255 得到 $[0,1]$。代码里写的是
`pixel[2] → 通道 0`、`pixel[1] → 通道 1`、`pixel[0] → 通道 2`，即**输入按 BGR 读、按 RGB 写**。
没有减均值、没有除标准差——换成要求 ImageNet 归一化的模型时，这两步要自己补，否则输出会整体失准
且不报错。

深度图的量纲单独处理：非有限值与小于等于 0 的读数一律置 0（`ToDepthTensor`），不参与后续反投影。
所以深度图里的「空洞」在张量里就是 0，不是 NaN。

## 数据流与接口

五段交接各自有一份可核对的契约；任何一段缺项都不会报错，只会让结果悄悄偏掉：

| 段 | 输入 | 输出 | 必须成立的契约 |
|---|---|---|---|
| 设备 → 驱动 | 原始帧 | `Image` / `PointCloud2` | `header.stamp` 是采集时刻，不是接收时刻 |
| 驱动 → 算法 | 上一条消息 | 同一消息 | RTPS 通道前 24 字节是前缀，反序列化前先跳过 |
| 时间戳 | `header.stamp` | 与位姿对齐的时刻 | 与 TF 查询用的是同一条时间轴 |
| 坐标系 | `header.frame_id` | 光学帧 / 激光帧 | 与标定文件里的帧名逐字相同 |
| 格式尺寸 | `encoding`、`width`、`height`、`step` | 算法可解释的像素矩阵 | `step` 乘 `height` 等于 `data` 的实际长度 |

前缀里没有时间戳，时间只在 protobuf 的 `header.stamp` 里——这条决定了解析顺序：先剥前缀，再反序列化，
最后才读时间。

## 参数

管线本身几乎没有旋钮，绝大多数行为在代码里固定。分清这两类，能省掉一半「改了没反应」的排查。

| 项 | 可调 | 取值来源 | 说明 |
|---|---|---|---|
| 输入尺寸 | 是 | `engine.input_width` / `input_height`，及各 `models` 条目 | 决定 letterbox 目标；与模型导出尺寸不一致会直接报形状错误 |
| 各任务尺寸 | 是 | `models[].input_width` / `input_height` | 分类 224、OBB 与语义 1024、深度 768，见[数学原理](03_math.md) |
| 结果坐标系 | 是 | `engine.camera_frame`，本仓库取 `camera_color_optical_frame` | 写进结果 `header.frame_id`；与 TF 不一致时投影失败 |
| 置信度与 NMS | 是 | `confidence_threshold` 0.25、`nms_iou_threshold` 0.7 | 见[数学原理](03_math.md)的参数一节 |
| 插值方式 | 否 | `cv::INTER_LINEAR` | 想改需要动代码 |
| 补边颜色 | 否 | 零填充 | 同上 |
| 归一化 | 否 | 仅除以 255 | 模型要均值方差时须改代码 |
| 通道顺序 | 否 | BGR 进、RGB 出 | 输入若是 RGB，红蓝会互换，检测精度下降但不报错 |

最后一行值得单独记：送进来的是 RGB 图像而不是 BGR 时，红蓝通道互换，彩色物体分数明显下降、
灰色物体几乎不变。这个症状很像「模型不行」，实际是管线约定没对上。

## 多传感器对齐

| 场景 | 对齐方式 |
|---|---|
| 两源同频 | 按 `stamp` 找最近匹配 |
| 相机高频、激光低频 | 以激光为基准，取最近图像 |
| 多相机 | 统一时钟，按曝光时刻对齐 |

第二行是常见配置：激光 10 Hz、相机 30 Hz，以激光为基准，图像实际降到 10 Hz 使用。

选基准的原则是**以低频源为基准**：以高频源为基准会让低频源被重复使用三次，时间上仍然只对得
上三分之一。

## 使用指南

接手一台新机器时，按这个顺序核四件事，每件都有一条命令或一个判据：

| 步 | 检查 | 做对了的样子 |
|---|---|---|
| 1 | `header.stamp` 与设备时间的关系 | 与曝光/扫描开始时刻一致，差值为常数而非随机 |
| 2 | `header.frame_id` | 与标定文件里的帧名逐字相同，不是「看起来差不多」 |
| 3 | 编码与步长 | `encoding` 与数据宽度匹配，`step × height` 等于 `data` 长度 |
| 4 | 与位姿的时间对齐 | 同一帧在静止与匀速两种状态下，投影像素都不漂 |

第 4 步是唯一能同时暴露时间戳与前缀错误的检查：静止时错位看不出来，只有运动时才显形。

跨进程 RTPS 帧先剥掉 24 字节前缀再反序列化：

```cpp
constexpr std::size_t kRtpsHeaderBytes = 24;
if (payload.size() <= kRtpsHeaderBytes) return false;

automsgs::msgs::sensor_msgs::Image image;
return image.ParseFromArray(payload.data() + kRtpsHeaderBytes,
                            static_cast<int>(payload.size() - kRtpsHeaderBytes));
```

## 验证

| 检查 | 方法 | 判据 |
|---|---|---|
| 时间戳 | 打印相邻帧间隔 | 与帧率一致，无尖峰 |
| 坐标系 | 点云投到地图 | 与地图墙体吻合 |
| 格式 | 显示原图 | 颜色与实物一致 |
| 尺寸 | 打印 `width/height/step` | `step` 与 `width×通道` 的关系符合预期 |
| 深度比例 | 对准已知距离的平面 | 读数与卷尺一致 |

第二条是最有效的整体验证：点云与地图吻合，说明时间戳、坐标系、内参三者都对。

## 失败模式

| 现象 | 原因 | 判据 |
|---|---|---|
| 点云整体偏移 | 外参缺一段 | 机器人转圈时点云跟着转 |
| 点云拉伸 | 内参错误 | 远近物体的比例不一致 |
| 检测类别整体偏移 | 颜色通道互换 | 画面颜色正常但类别命名错位 |
| 图像斜切 | `step` 按 `width×通道` 算 | 越往下越偏 |
| 深度全零 | 位深或比例错 | 检查 `16UC1` 与 /1000 |
| 深度大了 1000 倍 | 忘了毫米转米 | 读数与卷尺差三个数量级 |
| 延迟随时间增长 | 回调堆积 | 队列越积越长 |

## 失效条件

| 条件 | 后果 |
|---|---|
| 用处理时刻当 `stamp` | 运动中的观测与位姿错位 |
| 忽略 24 字节前缀 | 反序列化得到乱字段，不报错 |
| `frame_id` 不在 TF 树里 | 点云堆在原点 |
| `encoding` 与真实字节不符 | 颜色错、类别整体偏移 |
| `step` 按 `width×通道` 硬算 | 图像斜切 |

## 小结

六个节点、五段交接：时间戳用采集时刻，坐标系要补全两段变换，`encoding` 与 `step` 必须按真实
字节声明，尺寸要正确 letterbox。四类失真都不报错，靠「点云与地图吻合」这一条整体验证兜住。

## 延伸阅读

- 预处理与反投影公式：[数学原理](03_math.md)
- 推理与配置：[视觉检测](07_vision_detection.md)
- 障碍如何进代价地图：[障碍感知](08_obstacle_perception.md)
