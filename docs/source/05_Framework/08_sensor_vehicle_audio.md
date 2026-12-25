# 传感器、载具与语音

这三个域都不做规划，却决定了「算法拿到什么、底盘能执行什么、语音从哪来」。它们各有一个真正的
算法核心：传感器的多路合流调度、载具的运动学限幅、语音的到达方向估计。本页逐个讲清。

## 问题与适用场景

三处各有硬约束。传感器侧：激光 15 Hz、点云 10 Hz、里程计 50 Hz，下游按时间顺序消费才不出错，
但三路数据来自不同线程。载具侧：控制器给出的速度可能与底盘能力不符，越界指令会让驱动层行为
不可预测。语音侧：要从四路麦克风里估出说话人方向，才能让机器人转过去。

| 域 | 核心问题 | 本仓库的做法 |
|---|---|---|
| 传感器 | 多路异构数据按时间合流 | `OrderedMultiQueue` 合并派发 |
| 载具 | 指令限幅与模型抽象 | `KinematicsControl` + `VehicleInterface` |
| 语音 | 声源方位与唤醒 | 4 通道 GCC-PHAT |

## 传感器数据模型

`autonomy/sensor/` 是进程内的一层薄封装：把 `automsgs` 消息包成可派发的对象，供需要同步访问的实现使用。载具与语音分别是 `autonomy/vehicle/` 与 `autonomy/audio/`。

| 类型 | 枚举值 | Payload |
|---|---|---|
| `kOdometry` | 0 | `OdometryData` |
| `kLaserScan` | 1 | `LaserScanData` |
| `kPointCloud2` | 2 | `PointCloud2Data` |
| `kRange` | 3 | `RangeData` |

`Data` 基类只有四个方法：`GetType()`、`GetTime()`、`GetSensorId()`、`Dispatch(SensorConsumer&)`。
具体类型由模板 `Dispatchable<kType, Payload>` 提供，它在编译期把 `Dispatch` 绑到对应的
`consumer.On<类型>()` 调用上——没有虚函数分派开销，也没有 switch。

消费侧 `SensorConsumer` 的接线值得注意，它有四种回调但只有一种是真的接上的：

| 回调 | 实现 | 说明 |
|---|---|---|
| `OnOdometry` | `controller->UpdateOdometry(odom)` | **唯一内置接线** |
| `OnLaserScan` | `std::function` 钩子 | 默认空，调用即 no-op |
| `OnPointCloud2` | `std::function` 钩子 | 同上 |
| `OnRange` | `std::function` 钩子 | 同上 |

头文件注释写明了原因：「map/costmap wiring lives outside this module」。也就是说，指望这一层把点云
喂给代价地图是错的——它只提供派发点，具体接谁由上层决定。这也是判断「传感器数据没进地图」时
第一个该看的地方。

## 多路合流

`SensorCollator` 加 `OrderedMultiQueue` 解决了「三路不同频率的数据如何按时间顺序派发」：

![多路传感器合流的派发规则，以及三条限幅约束](images/fig_sensor_merge.png)

规则只有三条，但每条都有实际后果：

1. **里程计直通**。`AddSensorData` 里 `kOdometry` 直接 `Dispatch`，不进队列——它是控制回路的输入，
   排队会引入一拍延迟。
2. **其余按传感器分队列**。每个 `sensor_id` 一条 `BlockingQueue`，先进先出。
3. **每拍取各队列头部最早的一条**。

三路数据进入传感器层后的合并与派发关系：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  L["/scan 15 Hz"] --> C["SensorCollator"]
  P["/points 10 Hz"] --> C
  O["/odom 50 Hz"] -->|直通，不进队列| S["SensorConsumer"]
  C --> Q["OrderedMultiQueue"]
  Q -->|每拍取最早队头| S
  S --> T["controller.UpdateOdometry"]
  S -.->|可选钩子，默认空| M["地图 / 代价地图"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,S,Q process
  class L,P,O,T,M data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

派发选择可以写成一个取最小值：

$$
t^{*}=\min_{k\in\text{queues}}\ \text{head\_time}(q_k)
$$

每取走一条就重新比较一次，直到某一队列为空为止。空队列如果不允许结束，整条派发就停在那里：

$$
\text{blocked}\iff \exists k:\ q_k=\varnothing\ \wedge\ \neg\text{finished}(q_k)
$$

阻塞的队列被记进 `blocker_`，通过 `GetBlocker()` 读出来。这是排查「数据停滞」的唯一有效线索——
它直接告诉你是哪一路在拖。常见的两种：某路传感器停发，或者有人在 `Flush()` 之前就退出了。

还有两条不变式：

| 不变式 | 违反后果 |
|---|---|
| 单队列内的数据必须按时间递增 | `CHECK_LE` 直接 abort（不是告警） |
| 只有一条队列时直通，不比较 | 单传感器场景零开销 |

第一条是硬失败。上游若用「处理时刻」而不是「采集时刻」打时间戳，某路数据一抖动就会让进程崩在
`Non-sorted data on queue`。这是把时间戳规则（见
[消息集成](07_commsgs_integration.md)）落到实处的检查点。

`GetCommonStartTime()` 取各队列当前头部时间的最大值：

$$
t_{\text{common}}=\max_{k}\ \text{head\_time}(q_k)
$$

含义是「所有传感器都已经有数据的最早时刻」。融合类算法用它作为统一起点，避免用某一路的起始
时间去剪另一路尚未到达的数据。

## 载具限幅

`KinematicsControl::ApplyLimits` 按 `VehicleModel` 的动力学上限就地裁剪指令：

![载具限幅与声源定位](images/fig_vehicle_audio.png)

裁剪是**不对称**的，这是它与常见实现的主要差别：

$$
v_x\leftarrow\begin{cases}
\min(v_x,\ v_{\max}) & v_{\max}>0\\
v_x & v_{\max}=0
\end{cases}\qquad
v_x\leftarrow\begin{cases}
\max(v_x,\ -v_{\text{rev}}) & v_{\text{rev}}>0\\
v_x & v_{\text{rev}}=0
\end{cases}
$$

$$
\omega_z\leftarrow\mathrm{clamp}(\omega_z,\ -\omega_{\max},\ \omega_{\max})
$$

三处细节：

| 细节 | 含义 |
|---|---|
| 前进与后退用两个不同上限 | 倒车通常更保守，用一个绝对值会放宽倒车 |
| 每个上限 `> 0` 才生效 | 填 0 表示「不限」，不是「限制为 0」 |
| 角速度对称 | 左右转向没有语义差别 |

第二行最容易踩：`max_reverse_speed = 0` 的直觉是「禁止倒车」，实际是「不限倒车」。要禁止倒车，
得在更上层（控制器或命令门控）拦，而不是靠这里填 0。

加速度同理：`max_linear_acceleration` 与 `max_angular_acceleration` 在 `> 0` 时才裁剪，且用的是
对称界 $\pm a_{\max}$，没有「减速度单独设限」——真正的减速度限制在控制器的速度平滑里。

限幅后的指令经 `VehicleInterface` 交给底盘驱动，这一层不实现厂商 SDK：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  V["控制器 Twist"] --> K["KinematicsControl::ApplyLimits"]
  K -->|按 VehicleModel 裁剪| H["VehicleInterface"]
  H --> D["底盘驱动 / autodriver"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class V,K,H process
  class D external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`VehicleInterface` 只是模型侧抽象（初始化、读状态、下发指令），头文件注释明确写了
「厂商 SDK / 真实底盘不在此实现」，硬件 HAL 在 `autodriver/chassis`，经 `/cmd_vel` 与 `/odom`
解耦。所以换底盘不必改这一层，改的是驱动侧。

## 语音前端

语音链路是「四通道 → 方位 → 唤醒 → ASR」。方向估计用 GCC-PHAT（广义互相关 + 相位变换）：

$$
R_{12}(\tau)=\int_{-\infty}^{\infty}\frac{X_1(f)X_2^{*}(f)}{\lvert X_1(f)X_2^{*}(f)\rvert}e^{j2\pi f\tau}\,df
$$

$$
\hat\tau=\arg\max_{\lvert\tau\rvert\le \tau_{\max}}R_{12}(\tau),\qquad \tau_{\max}=\frac{d}{c}
$$

相位变换把幅度归一化掉，只保留相位差，因此对音量差异不敏感——这是它比直接互相关更适合远场
的原因。实现里 $c=343.2$ m/s，$d$ 由配置的 `mic_distance` 给出。

四只麦克风按对角分成两对（0–2 与 1–3），每对给一个角度：

$$
\theta_i=\arcsin\!\left(\mathrm{clamp}\!\left(\frac{\hat\tau_i}{\tau_{\max}},-1,1\right)\right)
$$

$\arcsin$ 只能给出 $[-90°,90°]$ 的范围，也就是「在轴的哪一侧」无法区分。代码用两对的**符号组合**
来定象限：取 $|\theta|$ 较小的那一对作为主轴，再由两对的相对符号推出真实方位，最后归一化到
$[0,360°)$。这一步没有任何统计模型，是纯几何判别，因此轴线附近的抖动会放大——这也是四麦阵列
在正对方向精度最低的原因。

| 组件 | 作用 |
|---|---|
| `fft` | 实数 FFT，补零到 2 的幂，返回 $N/2+1$ 谱 |
| `direction_detection` | GCC-PHAT + 双对角 + 象限判别 + 外参 YAML 加载 |
| `moving_detection` | 分帧能量判活（逐通道与整帧两种入口） |
| `asr_engine` | ASR 抽象，`available()` 决定是否可用 |

`direction_detection` 需要至少四路 RAW 通道，不足时打 `needs 4 RAW channels` 并返回 0 弧度——
不会抛异常，所以「方位恒为 0」往往是通道数不对而不是算法问题。

四路 RAW 音频经 GCC-PHAT 与双对角象限判别得到方位角：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  M["4 通道 RAW 音频"] --> G["GCC-PHAT 互相关"]
  G --> D["两对角 τ → 象限判别"]
  D --> A["方位角 → 唤醒 / ASR"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class G,D,A process
  class M data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 数据流与接口

三个域之间没有互相调用，接口都落在 autolink 通道与进程内回调上：

| 域 | 输入 | 输出 | 边界 |
|---|---|---|---|
| sensor | `/scan`、`/points`、`/odom` | `SensorConsumer` 的回调或钩子 | 只做合流派发；地图/代价地图接线在上层 |
| vehicle | 控制器 Twist | 限幅后的 Twist | 不做硬件 SDK；底盘 HAL 在 `autodriver` |
| audio | 4 通道 RAW 音频 | 声源方位角 | 不足四路返回 0 弧度，不抛异常 |

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `mic_distance` | float（`microphone.proto`），由阵列决定 | 对角麦间距 $d$，米 | 填小使角度被放大，填大会被压平 |
| `max_linear_speed` | double（`VehicleOptions`），由底盘给出 | 前进速度上限，米每秒 | 大于实际能力时指令被驱动截断 |
| `max_reverse_speed` | double，同上 | 倒车速度上限，米每秒 | 填 0 等于不限，不是禁止倒车 |
| `max_angular_speed` | double，同上 | 角速度上限，弧度每秒 | 大于能力时转向不到位 |

### 语音组件的选项

`AudioOptions` 在 `autonomy/audio/proto/audio.proto`，缺省值取自 `autonomy/audio/conf/audio.pb.txt`：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `audio_data_topic` | string，`/mic/cabin/audio` | 通用 PCM 输入 | 非绝对路径时校验失败，组件不启动 |
| `audio_detection_topic` | string，`/audio/detection` | 方位与活检测输出 | 同上 |
| `asr_result_topic` | string，`/audio/asr` | 开 ASR 后的完整结果 | 开 ASR 时非绝对路径即失败 |
| `speech_recognition_topic` | string，`/speech_recognition` | 兼容纯文本输出 | 留空不建 writer；非绝对路径失败 |
| `audio_event_topic` | string，`/audio/event` | **没有读取点**：只在 proto 与配置里 | 改了不影响任何行为 |
| `perception_topic` | string，`/perception/obstacles` | **没有读取点** | 同上 |
| `localization_topic` | string，`/localization/pose` | 只做绝对路径校验 | 没有消费者，填对也不改变输出 |
| `respeaker_extrinsics_path` | string，空 | 阵列到机体系的外参 YAML，空即单位阵 | 路径错时方位转不到机体系 |
| `cache_signal_time_sec` | int32，3 | 环形缓冲保留的 PCM 秒数 | ≤0 校验失败；过短截断唤醒窗口 |
| `enable_direction` | bool，true | GCC-PHAT 方位估计 | 三项全关时强制打开方位与活检测 |
| `enable_moving` | bool，true | 分帧能量判活 | 同上 |
| `enable_asr` | bool，false | 离线 Zipformer 识别 | 模型缺失只告警，不产出 ASR |
| `asr_model_dir` | string，空 | 模型目录；显式路径优先 | 缺文件时引擎不可用 |
| `asr_tokens` | string，空 | `tokens.txt`，空则用 model_dir 拼接 | 文件不存在即不可用 |
| `asr_encoder` | string，空 | `encoder.onnx` | 同上 |
| `asr_decoder` | string，空 | `decoder.onnx` | 同上 |
| `asr_joiner` | string，空 | `joiner.onnx` | 同上 |
| `asr_language` | string，`zh` | 识别语言标记 | 与模型语言不符时质量下降 |
| `asr_energy_threshold` | float，200 | 整帧 RMS 低于此值跳过识别；≤0 回落 200 | 过高时正常说话不触发 |
| `asr_prefer_asr_channel` | bool，true | 优先 CHANNEL_TYPE_ASR，缺失退回第一路 RAW | 关掉后固定用第一路 RAW |

模型文件按「显式路径优先，其次 `asr_model_dir` 拼接」解析：`tokens.txt`、`encoder.onnx`、
`decoder.onnx`、`joiner.onnx` 四个都要存在，缺一个引擎就不可用；组件只告警，方位与活检测继续跑。
识别固定 16 kHz、80 维特征、`greedy_search`，`max_active_paths` 为 4。
派发回调不是配置项，但有一个顺序约束：`SetDispatchCallback` 必须在数据到达前调用，否则数据被丢弃，
并且每 100 次丢包打印一条告警。

## 使用指南

要让点云进代价地图，必须在 `SensorConsumer` 上装钩子，别指望默认接线：

```cpp
sensor::SensorConsumer consumer;
consumer.controller = controller_server.get();          // 里程计已内置
consumer.on_point_cloud = [&](const sensor::PointCloud2Data& c) { costmap.Update(c); };

sensor::SensorCollator collator(consumer);
// 关键：回调里必须用同一个 consumer（它才带 controller 与钩子）
collator.SetDispatchCallback([&consumer](const std::string& /*id*/, std::unique_ptr<sensor::Data> d) {
  d->Dispatch(consumer);
});
```

调试合流时先确认没有 blocker：

```text
1. collator.SetDispatchCallback 是否已调用（否则数据直接丢）
2. GetBlocker() 指向哪一路（那一路没数据或没结束）
3. 该路时间戳是否单调（否则 CHECK_LE 直接 abort）
```

退出时记得 `Flush()`：它把每条队列标记为 finished，让派发把剩余数据放完。不 Flush 就析构会命中
`CHECK(entry.second.finished)`。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 数据完全不动 | 没设 `SetDispatchCallback` | 补回调，日志有 `has no dispatch callback` |
| 只有里程计在走 | 其余通道走队列，被 blocker 卡住 | 查 `GetBlocker()` |
| 进程 abort 报 `Non-sorted data` | 某路时间戳回退 | 改用采集时刻 |
| 点云没进代价地图 | `on_point_cloud` 钩子为空 | 显式接线 |
| 退出时 abort | 未 `Flush()` | 析构前 Flush |
| 倒车不受限 | `max_reverse_speed` 为 0 | 改为正值，或在上层拦 |
| 方位角恒为 0 | 通道数 < 4 | 检查音频源配置 |
| 方位在正前方抖动 | 轴线附近 arcsin 敏感 | 属几何限制，需靠多帧平滑 |

## 小结

传感器侧的关键是「里程计直通、其余合流」与两条不变式（队内有序、空队列即 blocker）；消费侧只有
里程计是内置接线，其余靠钩子。载具限幅不对称，且 0 表示不限而非禁止。语音用四麦两对 GCC-PHAT
出 $|\theta|$，象限靠符号组合判定。

## 延伸阅读

- 时间戳如何在层间换算：[消息集成](07_commsgs_integration.md)
- 融合后的里程计进哪：[里程计融合](../06_Localization/09_odometry_fusion.md)
- 语音事件如何触发任务：[任务类型](../17_Tasks/03_task_types.md)
- 通道的订阅语义：[通道](../03_Communication/03_channel.md)

接下来读：[坐标变换（transform 域）](09_transform.md)。
