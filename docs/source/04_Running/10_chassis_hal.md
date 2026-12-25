# 底盘驱动与安全门控

默认行为：`/cmd_vel` 先过安全门控限幅与看门狗，再交给厂商驱动；`/odom` 由 `RobotState` 派生，
不是驱动直接发。没有硬件时把 `backend` 改成 `stub`，用差分积分产出位姿，上层代码不用改。

本页范围：底盘六概念、八个通道、限速与时间戳规则、三种 backend 的差别与接厂商的步骤。传感器
驱动与载具限幅见[传感器、载具与音频](../05_Framework/08_sensor_vehicle_audio.md)，仿真后端见
[仿真概览](../12_Simulation/01_overview.md)。

## 六概念

| 概念 | 代码 | 作用 |
|---|---|---|
| `LocomotionModel` | `chassis/locomotion_model.hpp` | 差速、全向、阿克曼、足式、轮腿、人形六种运动学 |
| `MotionCommand` | `chassis/motion_command.hpp` | Twist 加可选运动意图（stand / walk / wheel） |
| `BodyState` | `vehicle_msgs.RobotState` | 位姿、速度、电量、标志位；`active_cmd_id` 存模式名 |
| `SafetyGate` | `chassis/safety_gate.hpp` | 限速、去横向、看门狗，位于厂商 SDK 之前 |
| `Capability` | `chassis/capability.hpp` | 启动画像 JSON，下游按 flags 编程 |
| `OperationalMode` | `chassis/operational_mode.hpp` | Idle → Armed → Moving → Docking / Fault / EStop |

作业附件（刷盘、刀盘、货箱门）走独立的 tool 通道，不混进 `/cmd_vel`。

## 八个通道

| 方向 | 类型 | 默认名 | 说明 |
|---|---|---|---|
| 进 | `geometry_msgs.TwistStamped` | `/cmd_vel` | 运动指令，可带时间戳 |
| 进 | `std_msgs.String` | `/chassis/mode` | `arm` `disarm` `estop` `clear_estop` `dock` 等 |
| 进 | `std_msgs.String` | `/chassis/tool` | 可选，如 `brush=1` |
| 出 | `vehicle_msgs.RobotState` | `/robot_state` | 状态全量，`active_cmd_id` 写模式 |
| 出 | `std_msgs.String` | `/chassis/mode_state` | 如 `armed,walk` |
| 出 | `std_msgs.String` | `/chassis/capability` | 能力 JSON |
| 出 | `vehicle_msgs.RobotEvent` | `/robot_event` | FAULT、E-STOP 等事件 |
| 出 | `nav_msgs.Odometry` | `/odom` | 由 `RobotState` 派生 |

八个通道名都可在 YAML 里改。改名的代价是上下游要同步：`/cmd_vel` 一改，控制器输出就没人接。

## 数据流与接口

![门控挡在驱动之前，状态沿回程线读回；三条边界是模式名、时间戳、stub 位姿](images/fig_chassis_flow.png)

这些类不在 `autonomy/` 下，而在兄弟包 `autodriver/chassis/`；在 `autonomy/` 里搜类名会一无所获。

| 环节 | 类 | 代码位置 |
|---|---|---|
| 读写通道 | `ChassisManager` | `autodriver/chassis/chassis_manager.cpp` |
| 限幅与看门狗 | `SafetyGate` | `autodriver/chassis/safety_gate.cpp` |
| 厂商适配 | `ChassisDriver` | `autodriver/chassis/<vendor>/` |

另一个容易误读的点：`ApplyVelocityCommand` 的形参叫 `ChassisCommand`，它就是 `TwistStamped` 的别名
（`autodriver/chassis/types.hpp` 里的 `using`），不是一个包含更多字段的新消息。

模式指令进 `ModeFSM`，工具指令进 `ApplyToolCommand`，都不经过运动学逆解。状态由驱动读、由
`ChassisManager` 补全：模式名写进 `active_cmd_id`，里程计由位姿与速度派生。所以 `/odom` 的频率
由 `odom_period_ms` 决定，与驱动自身的上报节奏无关。

## 数学原理

差速底盘把 $(v,\omega)$ 拆成左右轮速，$b$ 为轮距、$r$ 为轮半径：

$$
\omega_L=\frac{v-\omega b/2}{r},\qquad \omega_R=\frac{v+\omega b/2}{r}
$$

反解用于下发，正解用于回读。从左右轮速回到车体速度是同一组式子的逆：

$$
v=\frac{r\,(\omega_R+\omega_L)}{2},\qquad
\omega=\frac{r\,(\omega_R-\omega_L)}{b}
$$

$\omega$ 是两个大数相减再除以轮距，轮速量化误差 $\delta$ 在角速度上放大为 $2r\delta/b$。轮距越小，
同样的编码器分辨率换来的航向噪声越大——这也是仿真里里程计噪声要按 `wheel_separation` 缩放的原因。

全向与麦轮多两个自由度，逆解按厂商轮序排列；JetAuto 的实现对齐官方 `mecanum.py`，并对 3、4 号
电机取反。运动学选错不会报错：差速底盘收到横向速度时，门控会先把 `vy` 清零。

`stub` 后端用欧拉积分产出位姿，$\Delta t$ 只在 $(0,1]$ 秒内才生效：

$$
x_{k+1}=x_k+v_x\cos\theta_k\,\Delta t,\qquad
y_{k+1}=y_k+v_x\sin\theta_k\,\Delta t,\qquad
\theta_{k+1}=\theta_k+\omega_z\,\Delta t
$$

超过 1 秒的间隔被丢弃，是为了避免进程被挂起后一步跳出很远。

## 安全门控

| 规则 | 默认 | 行为 |
|---|---|---|
| 线速度上限 | YAML 1.0 m/s（示例配置 0.6） | 超出即裁剪到上限 |
| 角速度上限 | YAML 1.5 rad/s（示例配置 1.2） | 同上 |
| 横向速度 | 按 `locomotion` 推导 | 不支持横向时 `vy` 置 0 |
| 原地转 | 按 `supports_inplace_turn` 推导 | 阿克曼底盘在 `vx≈0` 时把 `wz` 置 0 |
| 看门狗 | `watchdog_ms: 200` | 200 ms 无新指令即零速 |
| 时间戳校验 | `command_max_age_ms: 0`（关闭） | 打开后要求 Unix 时间戳递增 |
| 解锁 | `require_arm: false` | 打开后必须先 `arm` 才接受 Twist |

时间戳这条最容易被忽略：打开后，缺失、未来、过期、重复的时间戳都会被拒；源租期与接收看门狗
中较早到期的一方触发零速。用单调时钟算截止时间，避免系统对时造成指令瞬间全部过期。

## 三种 backend

| backend | 库与组件 | 运动学 | 配置与 DAG |
|---|---|---|---|
| `stub` | 链入 `libautodriver.so` | 差分积分 | YAML 写 `backend: stub`，无需 DAG |
| `jetauto` | `libautodriver_jetauto.so` · `JetAutoComponent` | 麦轮或差速 | `config/chassis/jetauto.yaml` · `dag/chassis_jetauto.dag` |
| `l1w` | `libautodriver_l1w.so` · `L1wComponent` | 轮腿 | `config/chassis/l1w.yaml` · `dag/chassis_l1w.dag` |

JetAuto 走 USB 串口直连 STM32 控制板（`/dev/ttyACM0`，1 Mbaud），帧头 `0xAA 0x55`；
`params.simulate: true` 可跳过串口，供 CI 与无硬件环境使用。L1-W 需要
`autodriver/thirdparty/zsl1w` 或系统里的 `/opt/genisom_l1_sdk`，缺 SDK 时组件加载失败而不是静默降级。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `backend` | string，无默认 | 选择厂商驱动 | 名字拼错时启动报未知 backend |
| `locomotion` | string，`differential` | 决定逆解与横向能力 | 选了全向但底盘是差速，横向指令被清零 |
| `max_linear_speed` | double，1.0 | 线速度上限 | 大于底盘能力时指令被底盘截断 |
| `watchdog_ms` | int，200 | 断流后的停车时限 | 过大时断连后还会继续走一段 |
| `command_max_age_ms` | int，0 | 指令有效期，0 关闭 | 打开后不带时间戳的客户端全部被拒 |
| `odom_period_ms` | int，20 | 里程计发布周期 | 过小增加通道压力，过大让控制看到旧位姿 |

## 使用指南

真机启动走 launch，环境变量决定组件库与 DAG 从哪找：

```bash
export AUTODRIVER_PATH=$PWD/src/autonomy/autodriver
export AUTOLINK_LAUNCH_PATH=$AUTODRIVER_PATH/launch
export AUTOLINK_DAG_PATH=$AUTODRIVER_PATH/dag
export AUTOLINK_LIB_PATH=$PWD/build/autonomy/lib
export PATH=$PWD/build/autonomy/bin:$PATH
autolink launch start autodriver.launch
```

`autodriver.launch` 里底盘节点二选一：JetAuto 与 L1-W 的 `<module>` 只保留一个，另一个保持注释。
启动后用通道确认：

```bash
autolink channel echo /robot_state
autolink channel echo /odom
```

`/robot_state` 应出现递增的时间戳与模式名；给一条速度后 `/odom` 的位姿应连续变化。没有硬件时把
YAML 的 `backend` 改成 `stub`，同样的两条命令仍应看到位姿变化。

## 接一个厂商

1. 在 `chassis/<vendor>/` 实现 `ChassisDriver` 的 `ApplyVelocityCommand` 与 `ReadChassisState`。
2. 需要运动意图或工具时再覆盖 `ApplyLocomotionIntent` / `ApplyToolCommand`。
3. 注册后端：`REGISTER_CHASSIS_BACKEND(mybot, "mybot", CreateMyBotDriver);`
4. YAML 写 `backend: mybot`，选对 `locomotion` 与 `tools`。

厂商只填 `RobotState` 的硬件字段，模式名由 Manager 写入。这条边界保证换底盘时上层逻辑不变。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `/odom` 不动 | 没收到 `/cmd_vel`，或看门狗已触发零速 | 先 echo `/cmd_vel` 再查驱动 |
| 速度总比指令小 | 门控按 `max_*_speed` 裁剪 | 调大上限或降低指令 |
| 横向指令无效 | `locomotion` 不支持横向 | 换全向底盘或改由差速绕行 |
| 指令全部被拒 | `command_max_age_ms > 0` 但无时间戳 | 客户端补 Unix 时间戳 |
| `arm` 之前不动 | `require_arm: true` | 先发 `/chassis/mode` 的 `arm` |
| 组件加载失败 | 缺厂商库或 SDK 路径不对 | 查 `AUTOLINK_LIB_PATH` 与 SDK |

## 小结

底盘层把「指令」与「厂商协议」隔开：门控在驱动之前统一限幅、看门狗与时间戳，状态与里程计由
Manager 补全。三种 backend 只换驱动，不改通道；接新厂商是四步，注册名与 YAML 必须一致。

## 延伸阅读

- 载具限幅与传感器契约：[传感器、载具与音频](../05_Framework/08_sensor_vehicle_audio.md)
- 仿真里的同构底盘：[仿真概览](../12_Simulation/01_overview.md)
- 整机分层：[系统架构](../01_Instructions/03_system_architecture.md)
