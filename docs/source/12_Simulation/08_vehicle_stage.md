# 车辆抽象与舞台

「舞台」是仿真里承载机器人与场景的那一层：机器人在哪、朝向如何、传感器挂在哪。在 autosim 里
它由两个东西决定：一份 `RobotProfile`（几何与资产）和一份后端配置（场景与世界）。

![5 个 profile 与坐标链](images/fig_vehicle_profiles.png)

左表是 `autosim/autosim/robot/profiles.py` 里真实注册的 5 个机器人，右图是必须从第一段就对的坐标链。
最右一列 `root_height` 与「USD 有没有」这两栏，决定了这个机器人能在哪个后端上跑起来。

## 数学原理

差速机器人在仿真里按平面独轮车模型推进。$\lvert\omega\rvert$ 很小时退化为直线：

$$
x_{k+1}=x_k+v\cos\theta_k\,\Delta t,\qquad
y_{k+1}=y_k+v\sin\theta_k\,\Delta t,\qquad
\theta_{k+1}=\theta_k+\omega\,\Delta t
$$

其余情况用瞬时旋转中心（ICR）的闭式解，走的是精确圆弧而不是折线：

$$
R=\frac{v}{\omega},\qquad
x_{k+1}=x_k+R\bigl(\sin\theta_{k+1}-\sin\theta_k\bigr),\qquad
y_{k+1}=y_k-R\bigl(\cos\theta_{k+1}-\cos\theta_k\bigr)
$$

两式在 $\omega\to 0$ 时一致，代码按 $\lvert\omega\rvert<10^{-9}$ 分支。差别只在转弯：同样的
$\Delta t$，欧拉折线会把 90° 弯切成几段弦，圆弧解不会。

里程计噪声按路径长度累加，$\sigma$ 与走过的距离成正比：

$$
\sigma_{\text{odo}}=\eta\sqrt{s},\qquad s=\int\lvert v\rvert\,dt
$$

$\eta$ 是 `odometry_noise`（单位 m/√m），置 0 即关闭。用平方根而不是线性累加，是因为独立误差
随样本数按 $\sqrt{n}$ 增长。

## 一个 profile 里有什么

`RobotProfile` 是 frozen dataclass，字段固定：

| 字段 | 含义 | 缺了会怎样 |
|---|---|---|
| `urdf` | 几何与关节定义 | Habitat 加载失败 |
| `usd_robot` | Isaac 资产路径 | 为空时 Isaac 后端拒绝该 profile |
| `wheel_separation` | 轮距，米 | 差速积分算出的角速度错 |
| `base_link_height` | 基座相对地面的高度 | 车体陷地或悬空 |
| `sensor_frames` | `laser` / `imu` / `camera` 的帧名 | 点云找不到父帧 |
| `usd_prim` | USD 里的 prim 路径 | Isaac 里找不到对象 |
| `articulated` | 是否关节机器人 | 控制路径选错 |
| `root_height` | 静止姿态下最低点离地高度 | 见下一节 |
| `max_linear` / `max_angular` | 速度缺省上限（0.5 / 1.0） | 用实现缺省值 |

## 五个机器人

| profile | 轮距 | USD | articulated | root_height | 实际能跑的后端 |
|---|---|---|---|---|---|
| `turtlebot3_burger` | 0.160 | 有 | False | — | habitat / fake / isaac |
| `husky` | 0.512 | 有 | False | — | habitat / fake / isaac |
| `google_robot` | 0.500 | 无 | True | 0.1975 | habitat / fake |
| `unitree_go2` | 0.500 | 无 | True | 0.3848 | habitat / fake |
| `unitree_g1` | 0.500 | 无 | True | 0.7162 | habitat / fake |

后三个的 `wheel_separation` 都是 0.5——它们不走差速积分，这个字段对它们没有意义。

## root_height 不是随手填的

三个关节机器人只有 URDF，没有 USD。`root_height` 的取值来自「把 URDF 静止姿态的最低点放到地面上」：

| 机器人 | 最低点 | 值 |
|---|---|---|
| `google_robot` | 轮半径 | 0.1975 |
| `unitree_go2` | 足底 | 0.3848 |
| `unitree_g1` | 踝底 | 0.7162 |

填小了机器人陷进地面，碰撞体与地形互相穿插；填大了悬空，落体后才稳定，而传感器已经开始出数据。
两种都不会报错，只表现为「起步瞬间位姿跳一下」。

## 一道校验闸门

`isaac` 后端要求 `usd_robot` 非空。启动校验直接拦住组合不成立的情况：

```text
profile google_robot provides Habitat URDF assets; Isaac requires robot.usd_robot
```

也就是说上表里三个关节机器人在 Isaac 后端上**起不来**，能跑的是 `habitat` 与 `fake`。先跑
`--check-config` 能看到这条，比启动到一半再看见要快。

## 两条控制路径

| 路径 | 谁走 | 做了什么 |
|---|---|---|
| 差速积分 | `articulated=False` | `Plant.integrate_unicycle` 走精确圆弧解 |
| 关节指令 | `articulated=True` | 关节目标 / 策略驱动，`joint_command` 只对它们有效 |

`integrate_unicycle` 在 $\lvert\omega\rvert$ 显著时按圆弧推进，而不是欧拉折线；这在原地转向与
小半径转弯时差别明显。里程计噪声按路径长度累加，`odometry_noise=0` 时关闭。

配置层还有一条约束：`habitat.robot.joint_command` 与 `habitat.sensors.joint_states` 都要求
`articulated` 为真，否则校验期报错。差速底盘上填关节指令不会被忽略，而是直接失败。

## 舞台职责

| 职责 | 内容 | 出错表现 |
|---|---|---|
| 出生位姿 | 初始位置与朝向 | 出生在障碍里，一起步就碰撞 |
| 场景绑定 | 机器人所在世界 | 机器人站在场景外，四周一片空 |
| 传感器挂载 | 相对基座的安装 | 点云偏一个安装位移 |
| 生命周期 | 生成、重置、销毁 | 重复启动后状态叠加上一份 |

第一条最常见：`-s empty` 与带场景的两份配置，出生点不一样。

## 数据流与接口

舞台把三份输入拼成一个可运行的机器人：profile 给几何与控制路径，场景给世界，预设给后端与传感器。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
flowchart TD
  P["RobotProfile：URDF / USD、轮距"] --> ST["舞台：出生位姿、坐标系、传感器挂载"]
  W["场景 YAML：世界几何与出生点"] --> ST
  D["后端预设：后端、模式、传感器清单"] --> ST
  ST --> BE["仿真后端：Habitat / Isaac / fake"]
  BE --> CH["传感器通道：/scan、/camera/…、/odom"]
  CMD["指令通道：/cmd_vel 或 joint_command"] --> BE
```

| 输入 | 内容 | 缺了会怎样 |
|---|---|---|
| profile | URDF / USD、轮距、关节标志 | 启动即报缺资产 |
| 场景 | 世界几何与出生点 | 机器人站在空世界或障碍里 |
| 预设 | 后端、模式、传感器清单 | 用默认后端，传感器可能不全 |

| 输出 | 内容 | 说明 |
|---|---|---|
| 真值位姿 | 仿真内部状态 | 用于算 ATE，不直接当定位结果 |
| 传感器数据 | 点云、图像、IMU | 走 autolink 通道，下游不区分真假 |
| 关节状态 | 关节位置与速度 | 仅 `articulated=True` 的机型 |

下游组件只认通道，不认后端：同一份规划控制代码在 `fake`、`habitat` 与真机上运行，差别只在这里的
仿真保真度。

## 坐标链

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
flowchart TD
  A["world"] --> B["map"]
  B --> C["odom"]
  C --> D["base_link"]
  D --> E["sensor"]
```

仿真必须在第一段就对：世界系与地图系若不一致，定位会在启动时收敛到错误位置，而后续所有观测都
「自洽地错」。`sensor_frames` 里的三个名字要和 URDF 一致；改了 URDF 却没改这里，表现为点云在
可视化里堆在原点——因为找不到父帧。

## 多机器人

| 场景 | 做法 | 注意 |
|---|---|---|
| 单机 | 一个舞台一个机器人 | 默认 |
| 多机 | 同一舞台多个实例 | 命名空间与通道隔离，并改单实例锁 |

第二条有两个必做项：通道名要带命名空间，否则两台机器人互相收到对方的速度指令；实例锁
`/tmp/autosim.lock` 要各用各的路径（`AUTOSIM_INSTANCE_LOCK_PATH`），否则第二个进程直接被挡住。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `wheel_separation` | float，0.5 | 差速积分里的轮距 | 关节机器人不走差速，此值无效 |
| `root_height` | float，按机型 | 静止时最低点离地高度 | 小了陷地、大了悬空再落体 |
| `max_linear` / `max_angular` | float，0.5 / 1.0 | 速度缺省上限 | 与真实底盘不符时指令被截断 |
| `odometry_noise` | float，0.0 | 里程计噪声系数，m/√m | 调大后定位抖动，用于压测鲁棒性 |
| `watchdog_sec` | float，由调用方给 | 多久没指令就清零 | 过大时断流后仍按旧指令前进 |
| `articulated` | bool，按机型 | 选差速积分还是关节指令 | 填错时关节指令直接报错 |

## 使用指南

选 profile 只需两步：确认后端支持、确认出生位姿在场景内。

```bash
autosim --list                                   # 看有哪些后端、场景、机器人
autosim -b habitat -m nav -s kEZ7cmS4wCh -r unitree_go2
autosim -b habitat -s kEZ7cmS4wCh -r unitree_go2 --check-config
```

第三条只做配置与资产校验，不启动 Habitat，适合在 CI 与换机时先跑一遍。

跑起来后核对三件事，任一不成立都说明舞台没搭对：

1. `/odom` 的位姿在静止时不动，给速度后连续变化。
2. `/scan` 或相机点云的坐标系父帧能在坐标链里找到。
3. 换 `-s empty` 后机器人不再落在障碍里。

## 失效条件

| 条件 | 现象 |
|---|---|
| 用 `unitree_g1` 起 isaac | 校验期报 `Isaac requires robot.usd_robot` |
| `root_height` 与 URDF 不匹配 | 起步瞬间下沉或先落地再稳定 |
| 差速底盘填 `joint_command` | 校验期报需要 articulated |
| `sensor_frames` 与 URDF 不一致 | 点云堆原点，无报错 |
| 多机共用同一锁路径 | 第二个实例启动失败 |

## 小结

autosim 的车辆抽象是一份 `RobotProfile`：URDF、USD、轮距、基座高度、传感器帧名与 `articulated`
绑在一起。5 个机器人里 2 个带 USD、3 个只有 URDF；后者在 Isaac 上被校验直接拒绝。控制分差速积分与
关节指令两条路径，坐标链必须从 `world` 起就对。

## 延伸阅读

- 仿真概览与后端：[仿真概览](01_overview.md)
- 运动学与噪声：[仿真数学](03_math.md)
- 静态外参与坐标系：[坐标变换（transform 域）](../05_Framework/09_transform.md)

接下来读：[仿真综述](09_survey.md)。
