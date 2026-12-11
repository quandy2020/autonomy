# 自动回充

回充分两件事：**决定要不要回**与**把车对到桩上**。前者是纯判决函数，后者是一条曲率受限的控制律。
实现分在 `autonomy/task/charging/`：`auto_recharge.*` 管判决与自恢复，`dock/` 管对接过程，
`charging.*` 把两者接成任务。

![五个对接阶段、曲率受限控制律与三段判决](images/fig_charging.png)

上面一排是对接阶段与各自的超时；左边是控制律的公式与缺省值；右边是判决的优先级顺序，从上往下
第一条命中即返回。底部两行是要流的量，闭环节点只有 `/battery_state`、TF 与 `/cmd_vel` 三处。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| 固定充电桩、室内平整地面 | 首选 | 对接接律按圆弧收敛，地面起伏会让轮速与轨迹不符 |
| 需要无人值守长时运行 | 首选 + 打开自动回充 | 判决里带冷却与失败上限，避免反复撞桩 |
| 需要精确对位（接触式电极） | 可用，但要调容差 | 缺省退桩容差 0.05 m / 0.05 rad |
| 桩位经常移动 | 需配套识别插件 | 缺省 `SimpleChargingDock` 只做几何外推 |

## 算法：一段判决、一条控制律

### 电量归一化

上报进来的 SOC 有两种量纲，`BatterySocPercent` 先统一：

$$
\text{SOC}=\begin{cases}
100\cdot p & p\le 1.5 \\
 p & p>1.5 \\
100\cdot \dfrac{q}{c} & \text{无 percentage、但有 charge 与 capacity}
\end{cases}
\qquad \text{再截到}\ [0,100]
$$

分界取 1.5 是为了兼容「0–1 的百分比」与「0–100 的百分数」两种上报。代价是**百分数量纲下 1.5%
以下的读数会被当成 0–1 量纲**：报 1.2% 会被算成 120% 再截到 100%。电池快耗尽时上报 1% 左右的
设备要特别核这一条。

### 三段判决

`AutoRechargePolicy::Evaluate` 是一个纯函数，输入是采样快照，输出三选一（`IDLE` / `DOCK` / `UNDOCK`），
顺序即优先级：

| 顺序 | 条件 | 输出 |
|---|---|---|
| 1 | 未使能、电池数据过期（缺省 5 s）、或 SOC 非有限 | `IDLE` |
| 2 | 遥控接管且 `skip_if_teleop` | `IDLE` |
| 3 | 处于冷却期（失败或取消后 60 s） | `IDLE` |
| 4 | 连续失败 ≥ 3 且 SOC < 95% | `IDLE` |
| 5 | 正在充电、SOC ≥ 95%、且允许自动退桩 | `UNDOCK` |
| 6 | 未在充电且 SOC ≤ 20% | `DOCK` |

四个阈值构成一对迟滞：低于 20% 去充，高于 95% 才退。中间 75 个百分点是回差区，避免在阈值附近
反复启停。失败计数只在 `NotifySuccess` 里清零，`NotifyCancel` 只设冷却、不加计数——「取消」不算一次
失败，这是设计意图。

### 对接控制律

接近段用极坐标描述目标：$r$ 是到桩的距离，$\varphi$ 是目标朝向相对视线的偏角，$\delta$ 是车头相对
视线的偏角。曲率按下面的式子给出：

$$
\kappa=-\frac{1}{r}\left[k_\delta\Big(\delta-\arctan(-k_\varphi\varphi)\Big)
+\Big(1+\frac{k_\varphi}{1+(k_\varphi\varphi)^2}\Big)\sin\delta\right]
$$

第一项把偏角往「期望偏角 $\arctan(-k_\varphi\varphi)$」上拉，第二项是曲率反馈。拿到 $\kappa$ 之后速度按
曲率打折，再叠两道减速：

$$
v=\min\left(\frac{v_{\max}}{1+\beta|\kappa|^\lambda},\ v_{\max}\frac{r}{r_{\text{slow}}},\ \sqrt{2ra_{\text{dec}}}\right)
$$

第二项在进入 $r_{\text{slow}}$ 之内后线性降速，第三项是按减速度 $a_{\text{dec}}$ 算出的「刚好能停住」的
速度上界。最后 $\omega=\kappa v$，限到 $\pm\omega_{\max}$ 之后**回算** $v=\omega/\kappa$，保持曲率不变、
只降线速度——这样转弯时不会出现「速度被限了但角速度没限」的走样。

缺省值给出两个可以直接对照的量级：$v\in[0.1,0.25]$ m/s、$\omega\le0.75$ rad/s。

取 $\kappa=0.5$\,\text{m}^{-1}$，三项各算一次：

| $r$ | 曲率项 | 减速半径项 | 刹车项 | 实际取值 |
|---|---|---|---|---|
| 1.0 m | 0.227 | 1.00 | 1.00 | 0.227 |
| 0.3 m | 0.227 | 0.30 | 0.55 | 0.227 |

曲率项 $v_{\max}/(1+\beta|\kappa|^2)$ 与 $r$ 无关，所以两行都是 0.227。进入 $r_{\text{slow}}=0.25$ m 以内时减速半径项才会小于它；
在 $r=0.3$ m 处只是刹车项松开了（从 1.00 降到 0.55），曲率仍是最紧的约束。

**目标点外推。** `TickDock` 在把桩位转成机体坐标之前，沿（倒车模式下会先翻转 180° 的）桩朝向把目标点推出去 0.25 m。不推的话，
车会在离桩 25 cm 处就收敛到「位置误差为零」而停下；推出去之后，收敛点落在桩上，接触才会发生。

## 架构与状态机

| 阶段 | 做什么 | 超时 | 超时异常 |
|---|---|---|---|
| `NAV_TO_STAGING` | 导航到预备位 | — | 由导航侧报 |
| `INITIAL_PERCEPTION` | 插件给出细化桩位 | 5 s | `FailedToDetectDock` |
| `CONTROLLING` | 控制律接近，直到 `IsDocked` 或 `IsCharging` | 30 s | `FailedToControl` |
| `WAIT_FOR_CHARGE` | 等充电电流建立 | 5 s | `FailedToCharge` |
| `HOLD_CHARGE` | 充到 `hold_until_percent` | 由请求给 | — |
| `RETRY` | 回到 `CONTROLLING` 重试 | — | 最多 3 次 |

重试只对 `CONTROLLING`、`WAIT_FOR_CHARGE`、`HOLD_CHARGE` 三段生效。预备位导航失败或初次识别超时
**不重试**，直接失败——这两种情况重试也大概率同样失败，且车上可能已经不在安全位置。

退桩是另一条独立流程：先让插件 `DisableCharging`，再按同一条控制律退回预备位，容差 0.05 m / 0.05 rad，
最后必须确认 `HasStoppedCharging` 才算成功，整段超时由请求里的 `max_undocking_time` 控制（缺省 30 s）。

## 数据流与接口

| 输入 | 来源 | 用途 |
|---|---|---|
| `/battery_state` | 电池驱动 | SOC 与充电标志 |
| `/odom` 与 TF | 定位 | 位姿、把桩位转到机体帧 |
| 细化桩位 | 对接插件（`GetRefinedPose`） | 接近目标 |
| `DockRobot` 请求 | 任务层 / 桥接 | `dock_id`、`dock_pose`、`hold_until_percent` 等 |

| 输出 | 去向 | 说明 |
|---|---|---|
| `/cmd_vel`（`TwistStamped`） | 底盘 | 50 Hz，由 `controller_frequency` 决定 |
| `DockRobot` 反馈 | 任务层 / 桥接 | 当前阶段与结果 |
| 终态 | 任务层 | `SUCCEEDED` / `FAILED` / `CANCELED` |

## 参数

对接参数在 `DockingOptions`（`charging.pb.txt`），回充判决参数在 `AutoRechargeOptions`。下列缺省值都是
「配置为 0 或空时由代码补齐」的实际生效值。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `controller_frequency` | double，50.0 Hz | 对接指令周期 | 调低会让接近过程一顿一顿 |
| `initial_perception_timeout` | double，5.0 s | 初次识别等待 | 调太短在光学条件差时直接失败 |
| `wait_charge_timeout` | double，5.0 s | 接触后等电流 | 调太短，桩上电慢的型号会误报失败 |
| `dock_approach_timeout` | double，30.0 s | 接近段总时限 | 调太短在远处起对时来不及 |
| `undock_linear_tolerance` | double，0.05 m | 退桩位置容差 | 调大后车可能还挂在桩上就报完成 |
| `undock_angular_tolerance` | double，0.05 rad | 退桩角度容差 | 同上，作用于朝向 |
| `max_retries` | int32，3 | 可重试段的重试上限 | 调大在桩位偏时反复撞 |
| `dock_backwards` | bool，由配置决定 | 车头朝桩还是车尾朝桩 | 设反会让控制律朝反方向收敛 |
| `dock_prestaging_tolerance` | double，0.5 m | 预备位容差 | 调小可能永远到不了预备位 |
| `base_frame` / `fixed_frame` | string，`base_link` / `odom` | 坐标基准 | 与全栈不一致时桩位变换失败 |
| `cmd_vel_topic` | string，`/cmd_vel` | 指令输出 | 改成自定义通道时底盘要能收到 |

| 回充参数 | 缺省 | 作用 | 调错的后果 |
|---|---|---|---|
| `return_percent` | 20 | 低于此值去充 | 调高会频繁回充，调低可能半路没电 |
| `resume_percent` | 95 | 高于此值退桩 | 若不大于 `return_percent`，会被强制改成 `return+30` |
| `battery_stale_sec` | 5.0 s | 电池数据有效期 | 调大后旧数据仍驱动判决 |
| `cooldown_sec` | 60 s | 失败或取消后的冷却 | 调短会反复重试同一次故障 |
| `max_consecutive_failures` | 3 | 连续失败上限 | 调大在坏桩上反复撞 |
| `max_hold_charge_sec` | 14400 s | 充满后原地停留上限 | 调小会提前退桩，调大占用整机 |
| `auto_undock` | 由配置决定 | 充满后是否自动退桩 | 关闭时车会一直停在桩上 |
| `skip_if_teleop` | 由配置决定 | 有人接管时是否让路 | 关闭时可能与遥控抢底盘 |
| `battery_state_topic` | `/battery_state` | 电池通道 | 名称不符时永远收不到 SOC |

`resume_percent` 的强制修正容易被忽略：配置成 90 与 `return_percent` 20 没问题；配置成 15 会被改成 50，
而 15 以下的回差本意就没了。

## 使用指南

对接由任务层发起，最短路径是发一个 `DockRobot` 目标：

```bash
autolink channel echo --once /battery_state   # 先确认 SOC 有值且新鲜
autolink channel echo /cmd_vel                # 观察接近段的线速度与角速度
```

判断一次对接是否健康，按三个数看就够：

| 观察点 | 健康形态 | 异常含义 |
|---|---|---|
| 接近段线速度 | 从 0.25 递减到 0.1，无跳变 | 跳变说明曲率或目标在抖 |
| 接近段角速度 | 单调收敛，不来回摆 | 来回摆是 $k_\delta$ 偏大或桩位噪声大 |
| 阶段日志 | `dock staged` → `dock initial detection ok` → `dock contact` → `dock charging` | 卡在哪一段就查哪一段的超时 |

### 与其他任务的边界

回充任务会独占底盘：它在 `ROBOT_TASK_DOCK` 上运行，调度器只有一个独占槽，拿到槽就意味着其他任务不能再驱动底盘（它不按优先级排序）。自动回充是叠加在

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 初次识别一直超时 | 桩不在视野、或插件没配 | 查 `initial_perception_timeout` 与插件类型 |
| 靠近却在桩前停住 | 目标点没外推，或桩位朝向反了 | 核 `dock_backwards` 与插件给出的桩位 |
| 反复微调不接触 | 曲率限幅太紧或桩位抖动 | 放宽 `v_linear_min`，或给桩位加滤波 |
| 接触后报等待充电超时 | 电极脏、桩上电慢 | 调大 `wait_charge_timeout`，检查接触 |
| 充到 90% 就退桩 | `resume_percent` 被改小 | 确认它大于 `return_percent` |
| 坏桩上反复重试 | 重试与冷却阈值都偏松 | 降 `max_retries`，或依赖失败上限停手 |
| 电池 1% 却显示 100% | 上报用 0–100 量纲但低于 1.5 | 在驱动侧统一量纲，别在这里改阈值 |
| 遥控与回充抢底盘 | `skip_if_teleop` 关闭 | 打开它，或由调度器保证互斥 |

## 小结

自动回充分两层：监督器用一个纯函数决定 `IDLE` / `DOCK` / `UNDOCK`，靠 20% 与 95% 的迟滞加上 60 秒
冷却与 3 次失败上限避免反复折腾；对接引擎用一条曲率受限的控制律把车沿螺旋对到桩上，靠把目标点
外推 0.25 m 保证收敛点是接触而不是「差一点」。三段超时与可重试段的划分，决定失败时是自己再试还是
交回去。

## 延伸阅读

- 任务类型与开关：[任务类型](03_task_types.md)
- 任务所有权与抢占：[任务架构](05_architecture.md)
- 对接请求与结果字段：[任务接口参考](07_api_reference.md)
- 桥接侧的地图与回充接口：[RPC 总览](../15_Bridge/rpcs/02_service_overview.md)

章末向下：[开发工具指南](../18_Tools/00_guide.md)。
