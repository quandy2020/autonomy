# 里程计融合（平面 EKF）

轮式里程计在打滑时会给出错误的速度，陀螺在长时间积分后会产生航向漂移。两者误差的来源不同，
互相正交的部分可以互补。`autonomy/localization/fusion/` 用一个六维平面 EKF 完成这件事，
输入是原始轮速与陀螺，输出是 `odom → base_link` 的连续位姿。

这个模块是独立可执行文件 `autonomy.ekf`（autolink 节点名 `wheel_imu_ekf`），不依赖任何 SLAM
后端，也不需要雷达。

## 问题与适用场景

差速底盘的两轮编码器给出线速度与角速度，但轮子打滑、地面不平等情况会让角速度严重失准；
陀螺的角速度准确，积分成角度后却会缓慢漂移。若直接把陀螺角度当航向，几分钟后就偏出几度；
若只用轮速，转弯半径误差更大。融合的目标是「用陀螺的短期精度约束轮速的角速度，用轮速的
长期一致性约束陀螺的漂移」。

| 场景 | 结论 | 理由 |
|---|---|---|
| 差速底盘、有轮速与 IMU | 首选 | 两者互补，EKF 开销可忽略 |
| 只有轮速没有 IMU | 可用 | EKF 退化为轮速积分，方差按模型增长 |
| 只有 IMU | 不可用 | 滤波器以轮速作为初始化与预测的触发源 |
| 需要绝对位置 | 不够 | 这是里程计，误差随时间累积，需要 SLAM 或回环 |
| 阿克曼底盘 | 需改模型 | 当前模型是无侧滑的平面刚体，前轮转向角不在状态里 |

## 数学原理

状态是六维，前三个是位姿、后三个是机体系速度：

$$
\mathbf{x}=\begin{bmatrix}x & y & \theta & v_x & v_y & \omega\end{bmatrix}^{\mathsf T}
$$

预测用中点积分，先把航向推进半步，再用该航向把机体系速度转到世界系：

$$
\theta_{k+\frac12}=\theta_k+\tfrac12\Delta t\,\omega_k,\qquad
\begin{bmatrix}v_x^{w}\\ v_y^{w}\end{bmatrix}=
\begin{bmatrix}\cos\theta_{k+\frac12} & -\sin\theta_{k+\frac12}\\ \sin\theta_{k+\frac12} & \cos\theta_{k+\frac12}\end{bmatrix}
\begin{bmatrix}v_x\\ v_y\end{bmatrix}
$$

$$
x_{k+1}=x_k+\Delta t\,v_x^{w},\qquad y_{k+1}=y_k+\Delta t\,v_y^{w},\qquad \theta_{k+1}=\mathrm{wrap}\bigl(\theta_k+\Delta t\,\omega_k\bigr)
$$

中点积分而非欧拉积分，是因为转弯时欧拉积分会让轨迹向外偏，一圈下来位置误差与角速度成正比。

协方差按标准形式推进，$F$ 是对上式的雅可比，$Q$ 由「加速度噪声经由 $G$ 进入状态」构成：

$$
P_{k+1}=F_kP_kF_k^{\mathsf T}+Q_k,\qquad
Q_k=G_k\,\mathrm{diag}\bigl(\sigma_a^2,\ \sigma_a^2,\ \sigma_\omega^2\bigr)\,G_k^{\mathsf T}\Delta t
$$

$G$ 的前三行是 $\tfrac12\Delta t$ 乘以旋转矩阵的列，后三行是单位阵——含义是加速度先影响速度，
再以半步长影响位置。这也是中点积分在协方差里的体现。

两个观测都很简单，只取状态的一部分：

$$
H_{\text{wheel}}=\begin{bmatrix}0_{3\times3} & I_{3\times3}\end{bmatrix},\qquad
H_{\text{gyro}}=\begin{bmatrix}0&0&0&0&0&1\end{bmatrix}
$$

轮速观测三个分量，陀螺只观测 $\omega$。因为轮速直接观测角速度，陀螺与轮速在 $\omega$ 上会
互相拉扯：轮速方差大时陀螺占主导，反之轮速占主导。这就是融合权重的全部机制，没有额外调参。

## 数据流与接口

两条输入通道的时间戳不保证有序，所以节点先缓冲再排序：

![乱序缓冲：晚到的 0.30 s 轮速仍排在 0.32 s 陀螺之前](images/fig_ekf_reorder.png)

每条消息连同到达时刻入队，10 ms 一次的定时器把「已停留满 `reorder_delay`」的消息按时间戳
顺序放行。图上 0.32 的陀螺比 0.30 的轮速早到 8 ms，缓冲让它们仍以正确顺序进入滤波器。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["/wheel/odometry"] --> C[入队：按时间戳排序]
  B["/imu"] --> C
  C --> D{停留满 50 ms}
  D -->|是| E[EKF 预测 + 更新]
  E --> F["/odometry/filtered"]
  E --> G["/tf odom→base_link"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,B,E process
  class A,F,G data
  class D decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 默认通道 | 说明 |
|---|---|---|
| 输入 | `/wheel/odometry` | 轮速，必须是未经 IMU 融合的原始值 |
| 输入 | `/imu` | 陀螺角速度，`frame_id` 需能在 TF 中查到到 `base_link` 的旋转 |
| 输出 | `/odometry/filtered` | 位姿与速度，含 36 元协方差 |
| 输出 | `/tf` | `odom → base_link`，与输出位姿同一时间戳 |

节点在入队时做一轮校验，任何一项不通过都直接丢弃该条消息，而不是带着坏数据继续积分：

| 校验 | 条件 |
|---|---|
| 帧名 | 轮速 `header.frame_id` 必须是 `odom_frame`，`child_frame_id` 必须是 `base_frame` |
| 协方差 | 长度只能是 0 或 36；对角线不能为负，且必须是有限值 |
| 数值 | 速度、角速度必须全为有限值 |
| 顺序 | 时间戳必须晚于上一帧同类消息 |
| 陀螺外参 | `frame_id` 不以 `/` 开头，且能查到到 `base_link` 的旋转 |
| 协方差正定 | 轮速用 LLT、IMU 用 LDLT 检查，失败即丢弃 |

队列上限 4096 条，溢出时丢最旧的一条并限频告警。这个上限只在时间戳大面积乱序或传感器
停发时才会触发。

## 参数

全部参数来自 YAML，默认值取自 `localization/conf/cartographer/wheel_imu_ekf.yaml`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `wheel_topic` | string，`/wheel/odometry` | 轮速输入 | 与驱动不一致时滤波器永远不初始化 |
| `imu_topic` | string，`/imu` | 陀螺输入 | 同上 |
| `output_topic` | string，`/odometry/filtered` | 位姿输出 | 下游订阅错名称时拿不到数据 |
| `odom_frame` / `base_frame` | string，`odom` / `base_link` | 坐标系 | 与轮速消息里的帧名不一致时全部被拒 |
| `publish_tf` | bool，true | 是否发 `odom → base_link` | 关闭后 TF 树断开，下游全部失配 |
| `reorder_delay` | double，0.05 | 乱序缓冲时长，秒 | 必须小于 `wheel_timeout`，否则构造时抛异常 |
| `wheel_timeout` | double，0.5 | 轮速断流判定，秒 | 过大时断流后仍在用旧速度外推 |
| `wheel_velocity_variance` | double[3]，[0.0025]*3 | 轮速方差（vx, vy, yaw） | 填标准差会放大 25 倍以上，陀螺被压制 |
| `gyro_variance` | double，1e-4 | 陀螺方差 | 过小则轮速角速度几乎不起作用，打滑时航向被拖走 |
| `gyro_bias` | double，0.0 | 机体系航向角速度零偏 | 未标定时长时间原地旋转会漂移 |
| `acceleration_noise` | double，0.5 | 线加速度噪声谱密度 | 调大后更信任观测，响应快但抖动 |
| `angular_acceleration_noise` | double，0.5 | 角加速度噪声谱密度 | 同上，作用于 $\omega$ |

`wheel_velocity_variance` 与 `gyro_variance` 都是方差不是标准差。把 0.05 当标准差填进去，
实际方差是 0.0025 的二十倍，滤波器会过度信任陀螺。

## 断流行为

轮速中断时不外推，这是刻意的选择：

![断流后的方差补偿：轮速超时后预测失败，协方差随之放大](images/fig_ekf_outage.png)

断流超过 `wheel_timeout` 后 `Predict` 直接失败，陀螺更新也随之失败（它们共用同一个预测步骤），
位姿冻结在最后一次有效值。恢复时把断流时长一次性加到位置方差上：

$$
P_{xx}\leftarrow P_{xx}+(t-t_{\text{wheel}})I
$$

这个补偿的含义是「这段时间里位置可能偏了多远完全未知」，量纲上是秒对平方米，等价于假设
1 m/s 的不确定速度。图上 1 秒断流对应方差 +1.0 m²，标准差从 0.05 m 涨到约 1.0 m。

## 使用指南

```bash
./autonomy.ekf --config autonomy/localization/conf/cartographer/wheel_imu_ekf.yaml
```

启动后先确认三件事：输出频率与轮速一致、TF 在同一时间戳、协方差不是常数。

```bash
autolink channel hz /odometry/filtered
autolink channel info /tf
```

标定顺序建议如下，每一步都用静止或已知运动验证：

```text
1. 静止 60 秒：记录陀螺均值，写入 gyro_bias
2. 直线 5 米：核对里程与实测距离，偏差大则调 wheel_velocity_variance
3. 原地转 360 度：核对回零误差，偏差大则调 gyro_variance 与 angular_acceleration_noise
```

第 1 步不能跳过。未标定的零偏在静止时表现为航向缓慢偏转，而协方差不会提示这一点。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 从不输出位姿 | 轮速帧名与 `odom_frame`/`base_frame` 不符 | 对照驱动发布的 `frame_id` 改配置 |
| 航向缓慢偏转 | `gyro_bias` 未标定 | 静止测均值并填入 |
| 原地旋转角度偏大 | 陀螺方差过大，轮速角速度占主导 | 把 `gyro_variance` 降到 1e-4 量级 |
| 直线走得比实际远 | 轮径系数不准 | 先修正驱动侧轮径，再动滤波器 |
| 断流后位姿跳变 | 恢复时方差补偿生效 | 属预期；若跳变过大说明断流太久 |
| 启动即抛异常 | `reorder_delay` 大于等于 `wheel_timeout` | 保持 0.05 与 0.5 的关系 |
| 大量消息被丢弃 | 上游时间戳回退或重复 | 检查驱动是否用了非单调时钟 |

## 小结

平面 EKF 的机制很窄：六维状态、中点积分、两个线性观测。调参也窄，只有四个噪声量和两个
时间常量。它的价值在于把「打滑」与「漂移」这两类误差分开处理，而不在于精度上限——绝对
位置仍然要靠 SLAM。

## 延伸阅读

- 三个 SLAM 后端与进程结构：[定位架构](05_architecture.md)
- 激光 SLAM 的数学：[数学原理](03_math.md)
- Cartographer 的配置与建图：[Cartographer](07_cartographer/index.rst)
- 变换域与查询语义：[坐标变换（transform 域）](../05_Framework/09_transform.md)

接下来读：[定位综述](10_survey.md)。
