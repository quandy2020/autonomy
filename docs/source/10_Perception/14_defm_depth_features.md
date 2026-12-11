# 冻结 DeFM 深度特征

DeFM 是一个冻结的深度基础模型：输入一张米制深度图，输出一组空间 patch token 与一个全局
特征。它不解码出点云，也不输出占据栅格，只提供可被策略网络消费的特征。本仓库把它接入为
`perception/models/defm/DefmEncoder`，消费实际的 `automsgs::sensor_msgs::Image`。

## 问题与适用场景

深度图到控制的直接通路要求策略自己学会「从像素到可通行」的映射，样本效率低。预训练的深度
基础模型已经把这件事学过一次，冻结它、只取中间特征，可以用少量数据适配新场景。代价是特征
的语义与训练任务绑定，不保证对导航有用。

| 场景 | 结论 | 理由 |
|---|---|---|
| 策略网络需要深度先验 | 适合 | 冻结编码器，只训练下游适配层 |
| 需要点云或占据栅格 | 不适合 | DeFM 输出 token，不是几何 |
| CPU 推理 | 谨慎 | ViT-S/14 单帧推理在板上明显慢于 GPU |
| 多消费者共享同一帧 | 适合 | 缓存默认保留四帧，同帧只编码一次 |
| 需要实时性证明 | 需自行测量 | 缓存命中不等于推理预算达标 |

## 数学原理

ViT 把图像切成固定大小的 patch，每个 patch 线性投影成一个 token。给定输入
$224\times224$ 与 patch 边长 $P=14$，token 数为

$$
N=\left(\frac{224}{14}\right)^{2}=16^{2}=256
$$

这正是模型输出的 `patch_tokens [1,256,384]`：256 个 token，每个 384 维。全局特征
`[1,384]` 是所有 token 的聚合。深度先按通道归一化到 `normalized_depth [1,3,224,224]`，
三通道复制同一张深度，均值与标准差取自官方预处理，不是 ImageNet 的默认值。

深度图本身有两个必须处理的问题：无效值（0 或 NaN）与超量程。官方预处理会按无效掩码处理，
C++ 侧只做单位转换，不重写这部分逻辑。有效像素比例不足的帧不执行模型，避免用一张几乎全黑
的图产出误导性特征。

![DeFM 与策略的衔接](images/fig_defm_flow.png)

图中从深度图到 `Twist` 的每一步都不改变坐标系语义：深度在光学坐标系，token 没有坐标系，
下游策略把 token 与运动学、路径一起编码后再解码动作。

## 数据流与接口

| 名称 | 形状 | 类型 | 含义 |
|---|---|---|---|
| `depth_metric` | `[1,1,480,640]` | float32 | 米制深度，单通道 |
| `normalized_depth` | `[1,3,224,224]` | float32 | 官方预处理后的三通道输入 |
| `patch_tokens` | `[1,256,384]` | float32 | 空间 token，供下游注意力使用 |
| `global_feature` | `[1,384]` | float32 | 全图聚合特征 |

模型加载会检查名称、轴顺序、静态尺寸与元素类型。只比较元素总数不够——`[1,256,384]` 与
`[1,384,256]` 元素数相同，但轴顺序错了结果完全不同。目标尺寸必须是 14 的倍数，否则 patch
划分后余数被丢弃。

## 原生数据流与共享

1. 实际深度 Image 连同采集时间、光学坐标系及固定相机标定进入编码器。
2. 原生解码器处理 16UC1 / 32FC1、padding 和大小端；单位配置来自实际相机。
3. 模型图生成真实 tokens，并核验实际输出数量和有限性。
4. 同一份不可变 Image 的多个消费者获得相同的共享 const 结果。缓存默认保留四帧，后续控制
   周期只需编码新帧，不能把每周期预算机械计为四次推理。
5. 决策侧可读 patch/global 特征；适配过的策略通过 `PolicyPipeline::SetDepthFeatures`
   写入现有 RAW `TensorFrame` 和观测缓冲。
6. SanD 生成控制点后，样条求值、导数及起点约束仍委托给 `common/math/bspline.hpp`；现有
   NMPC / MPPI 接收 `automsgs::Path` 并输出 `TwistStamped`。几何 Path 不携带定时轨迹的
   动力学保证。

特征结果保留原 Image、原采集时间、标定修订、原分辨率有效像素掩码和原期限。无效或有效比例
不足的帧不执行模型。缓存命中、等待锁和实际推理均不得延长期限；默认最大观测年龄为 0.2 秒。
CPU parity 测试显式使用 10 秒期限，不能据此声称生产编码器满足 0.2 秒预算。

## 控制输入的严格适配

`MakeDefmTensorFrame` 只转发官方 patch/global 输出。策略侧须显式声明 mandatory RAW 输入
及完全一致的静态形状，禁止补零、截断、轴交换及重复归一化。现有 RAW 编码器也拒绝
payload/shape 不匹配与非有限特征。

有限采集期限写入现有进程内 `TensorFrame::valid_until_sec`，原时间戳保持不变。期限在观测
编码、策略推理后、原生跟踪后及安全过滤后检查。有限期限过期时不会走缺失模态的零填充分支。
`SetDepthFeatures` 要求已加载的适配模型，拒绝配置为 ZERO_FILL 的观测策略。

直接使用 `controller.pipeline().SetDepthFeatures(*features, input_name, "patch_tokens", now_sec, &error)`
可以消费编码器共享结果。应用应在自身生命周期及标定协调内完成实际传感器订阅和供给。本接口
没有安装第二套相机订阅，也不意味着原 SanD 权重已适配 DeFM。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| 输入分辨率 | 480×640，固定 | 与相机输出一致 | 尺寸不符时加载期就报错 |
| patch 边长 | 14，固定 | 决定 token 数 | 改成其他值需重新导出模型 |
| 缓存帧数 | 4 | 同帧复用的窗口 | 过小导致重复推理，过大占内存 |
| 最大观测年龄 | 0.2 秒 | 特征有效期 | 过期后策略侧拒绝使用该特征 |
| 有效像素下限 | 由预处理掩码决定 | 低于该比例不推理 | 设为 0 会让全黑帧也进入模型 |

## 使用指南

最短接入路径是三步：建编码器、编码一帧、把特征交给策略。三个调用都返回显式错误，不要忽略：

```cpp
#include "autonomy/control/controller/policy_controller/observation/defm_encoder.hpp"

DefmEncoderOptions options;
options.inference = /* 后端与模型路径，见 InferenceOptions */;
options.calibration = /* 标定与不可变修订号 */;
options.decoding = /* 字节布局、单位与分配策略 */;

std::string error;
auto encoder = DefmEncoder::Create(options, &error);
if (!encoder) {
    // error 里是布局、标定或后端初始化失败的具体原因
}

auto features = encoder->Encode(image, now_sec, &error);
if (!features) {
    // 过期、全无效或布局不符时返回空，不会用零填充冒充特征
}

if (!pipeline.SetDepthFeatures(*features, input_name, "patch_tokens", now_sec, &error)) {
    // 形状不符、特征已过期，或策略被配置成 ZERO_FILL
}
```

三个返回值都要判：`Create` 失败多半是模型或标定问题，`Encode` 失败多半是帧本身不可用，
`SetDepthFeatures` 失败才轮到策略配置。把它们混成一个错误码，现场就只能靠猜。

## 导出与验证

导出脚本为 `scripts/export_defm_depth_features.py`，需要显式提供官方源码、完整源码提交号、
实际预训练权重及其 SHA-256。权重严格加载，随后 `eval()` 并关闭参数梯度。

```bash
python3 scripts/export_defm_depth_features.py \\
  --source /path/to/official/defm \\
  --source-revision FULL_OFFICIAL_COMMIT \\
  --weights /path/to/defm_vit_s14.pth \\
  --weights-sha256 ACTUAL_CHECKPOINT_SHA256 \\
  --output /path/to/new/defm_bundle
```

输出目录必须不存在。只在实际 ONNX Runtime 与 Torch parity 成功后原子发布
`depth_features.onnx`、`parity.json` 和 `manifest.json`。fixture 来自独立 Torch 推理，
包含实际无效、负值及超量程输入，另核验常量与全无效输入的模型输出；全无效帧在原生编码器
入口仍被拒绝。

实际 native 检查使用 `AUTONOMY_DEFM_TEST_MODEL` 和 `AUTONOMY_DEFM_TEST_FIXTURE` 指向
容器中的真实产物，测试名为 `autonomy.perception.defm_encoder`。缺少模型或 fixture 会失败，
不能把跳过计为通过。测试还覆盖原生字节布局、大小端、单位、缓存共享、错误形状、原生 RAW
注入与过期零填充拒绝。

原生测试需要启用已有 `common/network/backend/onnx`。C++ SDK 根目录包含
`include/onnxruntime_cxx_api.h` 和 `lib/libonnxruntime.so`；仅安装 Python wheel 不会提供
这组 C++ 头文件。使用 `BUILD_ONNXRUNTIME=ON` 与 `OnnxRuntime_ROOT` 配置现有查找模块。
测试注册会检查 `autonomy_common` 实际是否具有 `AUTONOMY_HAS_ONNXRUNTIME`，缺少后端时在
configure 阶段失败。

```bash
python3 scripts/validate_native_exploration.py \\
  --manifest docs/validation/SOURCE_MANIFEST.json \\
  --report docs/validation/NEW_VALIDATION.json \\
  --defm-model /tmp/autonomy-defm-v2.47/depth_features.onnx \\
  --defm-fixture /tmp/autonomy-defm-v2.47/parity.json \\
  --defm-manifest docs/validation/2026-11-18-v2.47-defm-model-manifest.json \\
  --onnxruntime-root /tmp/autonomy-onnxruntime-1.23.2-sdk \\
  --artifact-wait-sec 0 --jobs 4
```

`SOURCE_MANIFEST.json` 是本次已同步源码清单，`NEW_VALIDATION.json` 必须尚不存在。模型和
fixture 在测试前后校验摘要，报告保存逐步日志。这里的 SDK 与模型位于容器临时目录，生产部署
须配置持久安装位置。具体运行记录及范围见
[原生检查](../17_Tasks/09_native_exploration_validation.md)。

## 尚需独立完成的验收

编码器与接口通过不证明 DeFM 特征已经训练成可导航的 SanD 条件，也不证明 SLAM、地图融合、
地图保存或实机平滑性完成。四帧的时序融合、相机位姿对齐及 DeFM-to-SanD 学习适配须由实际
导出策略定义与验证。LiDAR-only 需要独立真实输入及适配模型，不能合成 RGB-D 来填补深度历史。

tokens 不提供实测自由空间、clearance、覆盖完成或定位健康证据。共享样条的 C2 连续性不证明
最终 Twist 的 jerk 有界；底盘命令与停止安全仍需要执行侧核验。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `Create` 返回空 | 模型路径、标定或后端初始化失败 | 读 `error` 里的具体原因，不要先改分辨率 |
| `Encode` 返回空 | 帧过期、有效像素不足或布局不符 | 查时间戳与掩码比例 |
| 策略持续拒绝特征 | 特征已超 `最大观测年龄` | 提高编码频率，或放宽年龄上限 |
| 形状断言失败 | 分辨率或 patch 边长与导出不符 | 重新导出并重测张量一致性 |
| 板上帧率骤降 | ViT-S/14 在 CPU 上推理 | 改用 GPU 后端，或降采样后编码 |
| 同帧重复推理 | 缓存帧数为 0 或关键帧不命中 | 恢复默认缓存 4 帧 |

这些失败都不会返回「零特征」冒充成功：要么给出特征，要么返回空并写 `error`。下游拿到零填充只可能来自
策略侧的 `ZERO_FILL` 配置，那是显式选择的降级，不是编码器的默认行为。

## 小结

DeFM 提供的是特征而不是几何：输入米制深度，输出 256 个 384 维 token 与一个全局向量。它的
价值在于把深度先验冻结下来给下游复用，代价是特征语义与训练任务绑定、有效期只有 0.2 秒。

## 延伸阅读

- 深度相机的接入：[传感器管线](06_sensor_pipeline.md)
- 策略如何使用这些 token：[Policy 控制器](../09_Control/controller/07_policy_controller.md)
- 训练与导出全流程：[DeFM 与 SanD 训练](../09_Control/controller/10_defm_sand_training.md)

接下来读：[房间分割](15_room_segmentation.md)。
