# 探索局部控制的原生输入与命令校验

探索平台把控制器接在「原生」通道上：位姿从平台的实测里程计读，命令从平台的专用出口写，两端都不经过
全局话题。`ControllerServer` 为此新增了接收共享 Costmap 与 `NativeControllerIO` 的构造接口，用来装配
已有的 PolicyController、NMPC 与 MPPI。这一层没有新增消息、没有第二个优化器、也没有新的样条算法——
它只负责「哪些输入可信」与「哪些命令能出去」。

![命令的四种去向、停止距离的展开方式与启动关停顺序](../images/fig_native_command_gate.png)

左格是命令的四种结局，注意最后一条：零速提议被拒时只告警、不抛异常——那时已经没有更保守的动作可做。
中格是停止距离沿命令方向展开的几何，右格是启动与关停的顺序。下面两块是门控缺省值与 YAML 的必填键数。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| RGB-D 探索任务需要局部控制器 | 首选 | 位姿、地图、命令都在同一进程内闭环 |
| 需要把控制结果与地图版本绑定的验收 | 首选 | 每条命令都带地图与反馈的身份 |
| 通用导航、只需按路径走 | 不需要这一层 | 常规控制链路已够用 |
| 需要订阅全局 `/map` 的旧式部署 | 不适用 | 原生模式不订阅全局地图 |

## 算法

### 输入：位姿必须带身份

平台通过 `read_odometry` 提供与实际定位健康状态对应的校准底盘里程计。控制器不直接信任它，先查六项：

| 检查 | 不通过的含义 |
|---|---|
| 顶层 Header 与嵌套 Header 都存在且时间戳一致 | 位姿被拼接过，或来自不同的采集 |
| 地图帧与底盘帧与配置一致 | 坐标系错配，命令会打向错误方向 |
| 原始采集时间在有效窗口内 | 用的是旧位姿 |
| 位置与朝向都是有限值 | 上游除零或未初始化 |
| 四元数范数与 1 的偏差不超过 $10^{-3}$ | 朝向损坏，解出来的 yaw 无意义 |
| 位姿年龄不超过平台反馈窗口（上限 1 s） | 定位断流 |

任何一项不过都返回「无反馈」，**不回退到全局 TF**，也不用零填充速度伪装测量。短暂缺新位姿时，控制器
向同一原生出口发零速，等下一帧采集证据；超过有界窗口才终止 `FollowPath`。

### 门控：六类拒绝理由

提议的 `TwistStamped` 要过 `VerifyNativeCommand`，拒绝的理由分六类：

| 类别 | 触发条件 | 报错文本 |
|---|---|---|
| 包络 | 线速度或角速度超限 | `native command exceeds the planar drive envelope` |
| 身份 | 位姿的时间戳与朝向来源不一致 | `mismatched actual pose acquisition identity` |
| 数值 | 位姿里出现非有限值 | `nonfinite actual native pose` |
| 姿态 | $\lvert\lVert q \rVert^2 - 1\rvert > 10^{-3}$ | `invalid actual native pose rotation` |
| 溢出 | 停止距离算不出有限值 | `native stopping envelope overflow` |
| 几何 | 足迹、地面、净空检查不过 | 几何层给出的具体原因 |

### 停止距离

命令一旦发出，机器人在收到下一条命令之前还会继续走。这段距离必须提前空出来：

$$
d = v\,(t_{\text{wd}} + t_{\text{r}}) + \frac{v^{2}}{2\,a_{\text{brake}}}
$$

第一项是「最坏情况下多久才察觉到该停」（执行器看门狗加反应时间），第二项是按最小制动力算出的制动
距离。$v$ 取实测水平速度 $\sqrt{v_x^2+v_y^2}$ 与提议前向速度的**较大者**——机器人可能正被外部推着走，
只按提议速度算会低估。

展开方向就是命令方向，检查分两步：先查当前位姿下的完整圆形足迹，再查从当前位姿到停止终点的整条弦，
弦上每个中间足迹都要过。缺省参数下 $v = 0.4$ m/s 时
$d = 0.4 \times 0.6 + 0.16 / 1.0 = 0.4$ m，也就是说一条 0.4 m/s 的命令要预留约 40 cm。

两处细节决定了它不会过度保守：未知格子与地图外部仍拒绝运动；但当机器人侧向贴墙时，允许它沿「净空变好」
的方向离开，`escape_clearance_tolerance`（缺省 0.02 m）是这条逃生路径允许的近场亏欠上限。没有这条，
贴墙状态会被制动余量永久冻住。

还有一处避免重复计数：当地图本身已经含足迹膨胀（`footprint_inflated`）时，门控把机器人半径与水平余量
置零，只沿弦查格，不再叠一层半径。否则同一份膨胀被算两次，可通行区域会凭空缩小一圈。

### 输出：拒绝也走同一出口

`publish_command` 负责独立校验与实际写入。三条规则：拒绝或异常**不回退**到全局 `cmd_vel`；非零提议
被拒时经同一出口请求零速并报控制失败；零速提议本身被拒时只打一条告警并返回。

最后一条要专门记：零速写入成功只是**传输结果**，不是物理停止回执。真正的停稳需要底盘授权，见
[SanD 的物理时间轨迹与执行安全](08_sand_execution_safety.md)。

### 两种执行形态

探索视点采用「按行进方向到达，再原地旋转到观察航向」两段式：

| 段 | 做什么 | 校验 |
|---|---|---|
| 1 | 按行进方向到达观测点 | 位置漂移不超过 0.03 m |
| 2 | 原地旋转到观察航向 | 复用 `/spin`，校验累计转角与最终航向 |

这样避免差分底盘在路径首尾做不可跟踪的大角度掉头。给控制器的不再是「起点朝向终点」的斜穿路径，而是
两段各自可跟踪的动作。

PolicyController 的输入还有一条：两点或多点路径按**弧长均匀**采样到模型要求的固定点数，不再把首尾点
各复制成一段。复制首尾点会让采样点堆在两端，中间变稀，模型看到的速度分布是错的。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["read_odometry：实测位姿"] --> B{"六项身份检查"}
  M["共享 Costmap 与高度证据"] --> C["VerifyNativeCommand"]
  B -->|通过| D["控制器出提议"]
  B -->|不过| X["返回无反馈"]
  D --> C
  C -->|通过| E["publish_command 写底盘"]
  C -->|拒绝且非零| F["同一出口发零速 + 报失败"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,D process
  class A,M,X data
  class B decision
  class F failure
  class E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```


| 方向 | 项 | 说明 |
|---|---|---|
| 入 | `NativeControllerIO::read_odometry` | 实测底盘里程计，带采集时间与帧身份 |
| 入 | 共享 Costmap | 由平台提供，含高度证据；不是订阅来的全局 `/map` |
| 入 | `controller_image_topic` | Policy 的深度输入，只有显式配置才订阅 |
| 出 | `NativeControllerIO::publish_command` | 写 `command_topic`，拒绝不回退 |
| 出 | 控制结果 | `FollowPath` 的成功、失败或终止 |

原生模式**不订阅**全局 `/odom`、`/map`，也不订阅默认未配置的相机、点云与 BEV 通道。深度消息可以经平台
的独立光学帧别名转发，别名用实际相机安装链；它不改深度数值、分辨率或内参。

## 参数

门控参数在 `NativeCommandGateOptions`，缺省值如下：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `maximum_linear_speed` | double，0.4 m/s | 线速度包络 | 高于底盘能力时门控形同虚设 |
| `maximum_yaw_rate` | double，0.8 rad/s | 角速度包络 | 同上 |
| `maximum_feedback_age` | double，0.25 s | 反馈位姿最大年龄 | 调大后旧位姿仍驱动控制 |
| `maximum_map_age` | double，1.0 s | 地图采集最大年龄 | 调大后按旧地图判通行 |
| `actuator_watchdog` | double，0.5 s | 底盘最大陈旧命令间隔 | 与真实看门狗不符时停止距离算小 |
| `reaction_time` | double，0.1 s | 观测加派发的反应余量 | 调小会低估停止距离 |
| `minimum_braking_deceleration` | double，0.5 m/s² | 保守制动能力下界 | 填过大则制动距离被低估 |
| `escape_clearance_tolerance` | double，0.02 m | 逃生方向允许的近场亏欠 | 调到 0 会让贴墙状态冻结 |

YAML 侧（`--native_rgbd_config` 指向的平台文件）有两组键，**必填与可选要分清**：

| 键 | 是否必填 | 说明 |
|---|---|---|
| `controller_options_file` | 触发开关 | 写了它才创建控制服务 |
| `command_topic` | 必填 | 命令写往哪条通道 |
| `controller_image_topic` | 必填 | Policy 的深度输入 |
| `controller_camera_frame` | 必填 | 相机光学帧名 |
| `maximum_linear_speed` / `maximum_yaw_rate` | 必填 | 覆盖门控包络 |
| `actuator_watchdog` / `reaction_time` | 必填 | 覆盖停止距离的两项 |
| `minimum_braking_deceleration` | 必填 | 覆盖制动下界 |
| `maximum_feedback_age` / `maximum_map_age` | 可选 | 省略时用上表缺省 |
| `escape_clearance_tolerance` | 可选 | 同上 |

八个必填键是硬要求：一旦写了 `controller_options_file`，加载器对这些键用的是无默认值的读取，缺一个就
在启动阶段抛错。这与「给了默认值、忘了也能跑」的字段性质完全不同。

`controller_options_file` 本身还有两道校验：JSON 必须能解析成 `ControllerOptions` 且 `controller_plugins`
非空；请求的 `controller_id` 必须出现在该列表里。任何一条不满足都抛异常——平台**不会**静默挂一个别的
控制器上去。

## 使用指南

平台配置的最小形态：

```yaml
controller_options_file: actual-controller-options.json
command_topic: /validation/exploration/run/cmd_vel
controller_image_topic: /validation/exploration/run/native/control_depth
controller_camera_frame: native_exploration_camera
maximum_linear_speed: 0.5
maximum_yaw_rate: 1.0
actuator_watchdog: 0.5
reaction_time: 0.1
minimum_braking_deceleration: 1.2
```

这组数是示例，不是推荐值：`actuator_watchdog` 与 `minimum_braking_deceleration` 必须来自真实平台配置与
实测，代码只能保证「用了你填的数」，不能证明硬件达到了这个数。

用谁来跑由 JSON 里的 `controller_plugins` 与请求的 `controller_id` 共同决定。SanD 侧继续用已有的
`PolicyConfig`、完整控制点与公共 `common/math` B 样条求值；`sand_tracker` 取 `MPPIController` 或
`NMPCController` 时调用的仍是原有实现。

MPPI 有一处必须对齐：`model_dt` 要与实际控制周期一致。控制频率 10 Hz 时 rollout 的 `model_dt` 应为
0.1 秒；沿用 0.05 秒的配置会让每次 rollout 只覆盖预期时长的一半，现象是「控制器偏保守、跟不上路径」。

## 生命周期

启动顺序固定为四步，是为了避免任务 owner 的 mapper 回调与资源初始化竞争：

1. 建定位读者；
2. 建命令出口与完整深度出口；
3. 建控制服务；
4. 发布原生任务配置（此时 owner 的回调才会进来）。

关停顺序相反：先撤销非零命令许可，再由独立的 `ReaderRetirement` 清理本次的提供者与深度转发读者，最后
关闭 `ControllerServer`。顺序颠倒会让「已经决定停」到「真的停」之间出现一段还能下发的窗口。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动即报配置加载失败 | JSON 无法解析，或 `controller_plugins` 为空 | 核 JSON 与 proto 字段名 |
| 报请求的控制器不在列表里 | `controller_id` 与 `controller_plugins` 的 id 段不一致 | 对齐两者 |
| 启动阶段报缺键 | 八个必填键少了一个 | 补齐；它们没有默认值 |
| `FollowPath` 立刻失败 | 位姿身份检查不过 | 看日志里是哪一条身份错误 |
| 频繁 `mismatched actual pose acquisition identity` | 平台拼了两种来源的位姿 | 只保留实测底盘里程计 |
| 命令一律被判超包络 | 门控包络比控制器输出小 | 对齐 `maximum_linear_speed` 与控制器上限 |
| 贴墙时完全不动 | `escape_clearance_tolerance` 为 0 | 给一个小余量，让逃生方向可用 |
| 可通行区域莫名变小 | 地图已膨胀，同时又按半径查了一遍 | 确认 `footprint_inflated` 被正确设置 |
| 控制器跟不上路径 | MPPI 的 `model_dt` 与控制周期不符 | 按控制频率改 `model_dt` |
| 零速也报控制失败 | 零速被拒时应只告警 | 若抛异常，说明走的是非零分支，核提议速度 |

## 验证边界

v2.70 与 v2.71 的原生测试覆盖：状态年龄与身份、无全局回退、命令拒绝、原生注册，以及扩大停止包络后的
障碍与未知高度拒绝。SpaceHero 上原生回归 38/38 通过。

这些是接口与拒绝逻辑的测试。它们**不能**证明机器人已经动起来、也不能证明探索完成；真实控制运行的模型
配置、原始日志与整体探索状态见[探索原生构建与验证](../../17_Tasks/11_native_exploration_validation.md)。

## 小结

原生控制出口的复杂度集中在三处：位姿要有身份（六项检查，不过就返回无反馈，绝不回退全局 TF）、命令要
过门（六类拒绝理由，其中停止距离 $d = v(t_{\text{wd}}+t_{\text{r}}) + v^2/2a$ 沿命令方向展开）、拒绝也要
走同一出口（非零被拒发零速并报失败，零速被拒只告警）。再加上八个必填的 YAML 键与固定的启动关停顺序，
就是这一层的全部约束。

## 延伸阅读

- 它调的几何校验本体：[几何安全与目标适配](../../05_Framework/12_geometry_safety.md)
- 执行准入的几何快照：[SanD 的物理时间轨迹与执行安全](08_sand_execution_safety.md)
- 探索任务的整体装配：[探索原生构建与验证](../../17_Tasks/11_native_exploration_validation.md)
- 控制器插件怎么挂、每拍什么顺序：[控制架构](../01_architecture.md)
