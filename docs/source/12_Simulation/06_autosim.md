# autosim

autosim 是仓库根目录下的 Python 仿真包（`autosim/`），负责场景加载、后端适配与通道桥接。
它不参与 C++ 构建，也不依赖 ROS：传感器数据直接写 autolink 通道，控制指令从同名通道读回。
本页说明它的后端协议、底盘模型、通道约定与参数。

## 问题与适用场景

算法在实车上调试的成本很高：一次碰撞可能损坏硬件，一次改参要重新部署。仿真需要提供三样
东西才能替代实车：与真机一致的通道契约、可复现的场景、以及不会「作弊」的物理。前两项决定
算法能否直接跑，第三项决定仿真结论是否可信。

| 场景 | 结论 | 理由 |
|---|---|---|
| 导航与 SLAM 回归 | 首选，Habitat + MP3D | 有真实户型与渲染，激光由深度生成 |
| 纯算法联调、无 GPU | 用 `fake` 后端 | 只有平面栅格与运动学，启动秒级 |
| 机械臂与操作 | 用 `mujoco` 或 `isaac` 后端 | MuJoCo 跑 URDF 关节运动学；Isaac 提供 PhysX 接触 |
| 复用 Gazebo SDF 世界 | 用 `gzsim` 后端 | 内置无头 Gazebo Sim server，盒射线传感 |
| 数据采集与回放 | 用 LeRobot 导出 | 可把帧序列直接落盘 |
| 需要精确轮胎打滑 | 不适用 | 底盘是无侧滑单轨模型 |

## 后端协议

五个后端实现同一个 `WorldBackend` 协议，`runner` 只依赖协议，不按后端名字分支：

| 方法 | 语义 |
|---|---|
| `reset(x, y, yaw)` | 传送到指定位姿并清空瞬态传感器状态 |
| `set_pose(x, y, yaw)` | 设置平面位姿，地图坐标系为 z 轴朝上 |
| `pose()` | 返回 `(x, y, yaw)` |
| `step()` | 推进一个控制 tick，允许为空实现 |
| `eye_height()` | 传感器高度，米 |
| `linspace_angles(...)` | 按后端的角度约定生成波束角 |

可选能力（环绕相机、导航网格采样、回退 TF 等）通过 `supports_*` 声明，调用方先问能力再调用。
这条约定让 `fake` 后端可以只实现必需方法，而不必伪造不支持的传感器。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[run.py / python -m autosim] --> B[settings 校验]
  B --> C[registry.create_backend]
  C --> D[runner 主循环]
  D --> E[robot.plant 底盘]
  D --> F[bridge 传感器]
  F --> G["/scan /points /tf /clock"]
  H["/cmd_vel"] --> D

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class F entry
  class B,C,D process
  class G,H data
  class A,E external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 底盘模型

仿真里的机器人不是「指令即速度」。指令先被限幅，再经速率限制，最后按圆弧积分：

![速率限制与圆弧积分](images/fig_autosim_plant.png)

指令到达时先夹到 `±max_linear` 与 `±max_angular`，然后按「加速用 `max_linear_accel`、减速用
`max_linear_decel`」的一阶速率限制逼近：

$$
v_{k+1}=v_k+\mathrm{clip}\bigl(v_{\text{cmd}}-v_k,\ -d\,\Delta t,\ a\,\Delta t\bigr)
$$

其中 $a$ 为加速上限、$d$ 为减速上限，两者都小于等于 0 时退化为瞬时时（`slew_rate` 直接返回
目标值）。

位置积分用梯形平均速度，而不是直接用 $v_{k+1}$：

$$
\bar v=\tfrac12\bigl(v_k+v_{k+1}\bigr),\qquad \bar\omega=\tfrac12\bigl(\omega_k+\omega_{k+1}\bigr)
$$

再按瞬时转动中心（ICR）的闭式解推进一个周期：

$$
\theta'=\theta+\bar\omega\Delta t,\qquad R=\frac{\bar v}{\bar\omega}
$$

$$
x'=x+R\bigl(\sin\theta'-\sin\theta\bigr),\qquad
y'=y-R\bigl(\cos\theta'-\cos\theta\bigr)
$$

$\bar\omega$ 趋近 0 时退化为直线积分。用闭式解而不是小步欧拉，是为了让高角速度下的轨迹仍然
闭合——一圈下来回到原点，而不是螺旋外扩。

## 看门狗

超过 `watchdog_sec` 没有收到新指令时，指令被清零，但速度不会立刻归零，而是按减速度刹停：

$$
\text{若 } t-t_{\text{cmd}}>t_{\text{wd}}:\quad v_{\text{cmd}}\leftarrow 0,\quad
v\ \text{按}\ d\ \text{下降}
$$

这一点决定了断流时的行为是可预期的：从 0.5 m/s 刹到 0 需要 $0.5/1.2\approx0.42$ 秒，与真机
急停的物理过程一致。把指令直接置零而不减速，会让仿真里的急停看起来比实车更「干脆」。

## 数据流与接口

| 通道 | 方向 | 内容 |
|---|---|---|
| `/cmd_vel` | 入 | 速度指令，类型由 `cmd_vel_type` 决定 |
| `/scan` | 出 | 二维激光，默认 15 Hz、360 束、0.1–30 m |
| `/points` | 出 | 三维点云，默认关闭，开启后为 32 线 |
| `/tf`、`/tf_static` | 出 | `map → odom → base_link → 传感器` |
| `/clock` | 出 | 仿真时间 |
| `/odom`、`/gt/pose` | 出 | 带噪里程计与可选真值 |
| `/footprint` | 出 | 足迹多边形，供可视化与控制共用 |
| `/robot_description` | 出 | URDF 文本，autoviz 用它渲染模型 |

`cmd_vel_type` 是必须对齐的一项。控制端发的是 `TwistStamped`，若仿真侧按裸 `Twist` 解码，
头部字节会被当作速度分量，结果是一串 NaN 指令被丢弃，机器人一动不动，且不报错。仓库默认
配置写的是 `twist_stamped`，改协议时要同步改这里。

`tf.publish_map_odom` 由运行模式强制决定：`nav` 模式下仿真发布 `map → odom`（漂移已修正），
`slam` 模式下不发布，交给定位后端。两个都发会出现两套 `map → odom`，位姿来回跳。

## 参数

机器人段参数默认值取自 `autosim/config/habitat.yaml` 的 `habitat.robot`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `control_hz` | float，50.0 | 控制与积分频率 | 允许范围 `[15, 1000]`，超出时启动即报错 |
| `watchdog_sec` | float，0.5 | 指令超时判定，秒 | 过大时断流后仍在动；为 0 表示立即停 |
| `max_linear` / `max_angular` | float，0.5 / 1.0 | 指令限幅 | 小于算法输出时算法看起来「调不动」 |
| `max_linear_accel` | float，0.8 | 加速上限，m/s² | 为 0 时退化为瞬时响应，仿真过于理想 |
| `max_linear_decel` | float，1.2 | 减速上限，m/s² | 小于加速时刹车比起步慢，轨迹过冲 |
| `max_angular_accel` | float，2.0 | 角加速度上限，rad/s² | 过大会消失转向的惯性感 |
| `wheel_separation` | float，0.160 | 轮距，米 | 影响轮速里程计与原地转向半径 |
| `cmd_vel_type` | string，`twist_stamped` | 指令消息类型 | 与控制端不一致时指令全丢 |
| `block_motion` | bool，habitat 为 true，mujoco 与 gzsim 为 false | 拒绝走出地图或导航网格的位移 | habitat 关掉会穿墙；mujoco 与 gzsim 需显式打开才拦 |
| `map_frame` / `base_link_height` | string / float，`map` / 0.01 | 坐标系与贴地高度 | 高度错会让激光平面切到地面或悬空 |

传感器段参数以 `lidar_2d` 为例：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `rate_hz` | float，15.0 | 出帧频率 | 高于控制频率时同一 tick 重复采样 |
| `num_beams` | int，360 | 每帧波束数 | 与算法假设不符时栅格出现放射状条纹 |
| `range_min` / `range_max` | float，0.1 / 30.0 | 量程，米 | 量程过大时远处噪声进入建图 |
| `noise` | float，0.0 | 测距高斯噪声标准差 | 为 0 时仿真过于干净，掩盖鲁棒性问题 |
| `frame` | string，`laser_link` | 传感器坐标系 | 与 URDF 不一致时外参查不到 |

## 使用指南

启动器是 `autosim/scripts/run.py`，后端、模式、场景、机器人都在命令行上选：

```bash
python3 autosim/scripts/run.py -b habitat -m slam -s 17DRP5sb8fy -r turtlebot3_burger
python3 autosim/scripts/run.py -b fake -m nav
python3 autosim/scripts/run.py -b mujoco -m nav
python3 autosim/scripts/run.py -b gzsim -m nav
python3 autosim/scripts/run.py -b isaac -m nav -r husky
```

配置是「层层覆盖」的：`-c` 指定基础 YAML，文件里的 `extends:` 再指向场景或机器人片段，
后面的覆盖前面的。换机器人只改 `-r`，不必复制整份配置。

`-b isaac` 只对带 USD 资产的 profile 有效。`google_robot`、`unitree_go2`、`unitree_g1`、
`test_arm`、`panda` 五个只有 URDF，校验期会直接报 `Isaac requires robot.usd_robot`；
它们能跑的是 `habitat`、`mujoco`、`fake` 与 `gzsim`。关节入口只在 `habitat` 与 `mujoco`
生效，`fake` 与 `gzsim` 只驱动 kinematic 底盘。五条命令先跑 `--check-config` 更省时间。

跑完一步要确认的三件事：

```bash
autolink channel hz /scan      # 是否达到 rate_hz
autolink channel hz /clock     # 仿真时间是否在推进
autolink channel echo /cmd_vel # 控制端发的类型与仿真端是否一致
```

`fake` 后端不需要任何渲染依赖，适合在没有 GPU 的机器上做控制与规划回归。它的场景由程序生成，
类型包括 `posts`、`maze`、`random_forest`、`random_room`、`perlin` 等，靠 `scenario.type`
与 `seed` 复现。

`BACKENDS` 常量与 `-b` 的 choices 都含 `habitat`、`fake`、`isaac`、`mujoco`、`gzsim` 五个名字。
注册顺序、能力位与未注册目录见[仿真架构](05_architecture.md)。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 机器人按指令不动，无报错 | `cmd_vel_type` 与控制端不一致 | 改为 `twist_stamped` |
| 走到墙边停住 | `block_motion` 拒绝了越界位移 | 属预期；检查地图与起点是否合理 |
| 激光有放射状条纹 | 波束数与分辨率不匹配 | 调整 `num_beams` 或代价地图分辨率 |
| 仿真时间不推进 | `/clock` 未发布或订阅方未启用仿真时间 | 检查 `clock.enabled` |
| 断流后立刻停住 | `max_linear_decel` 为 0 或很大 | 设为接近真机的 1.0–1.5 m/s² |
| 启动报 `control_hz` 越界 | 配置值不在 `[15, 1000]` | 改回 50 |
| 位姿在两套 `map → odom` 间跳 | 模式与仿真 TF 设置冲突 | `slam` 模式下关闭 `publish_map_odom` |
| 启动报缺 `mujoco` 包 | 未安装 MuJoCo extra | 安装 `autosim[mujoco]` |
| `gzsim` 启动失败 | 找不到 `ign` / `gz` CLI | 安装 Gazebo Sim Fortress 并检查 PATH |
| 关节指令不生效 | 选了只驱动底盘的 `fake` 或 `gzsim` | 改用 `habitat` 或 `mujoco` |

## 小结

autosim 的边界很清晰：后端只实现 `WorldBackend` 协议，底盘是无侧滑单轨模型加一阶速率限制，
数据全部经 autolink 通道进出。调参的关键三项是 `control_hz`、`watchdog_sec` 与 `cmd_vel_type`，
任一项错了，后面的算法调试都没有意义。

## 延伸阅读

- 仿真整体结构：[架构](05_architecture.md)
- 后端如何选择：[概览](01_overview.md)
- 仿真时间与真值：[数学原理](03_math.md)
- 机器人资产与场景：[使用指南](04_usage.md)

接下来读：[Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md)。
