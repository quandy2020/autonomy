# 使用指南

仿真配置由三层拼成：后端预设（`config/{backend}.yaml`）、机器人描述（`config/robots/*.yaml`）
与场景文件（`config/scenes/*.yaml`）。本页的数字都取自 `autosim/config/*.yaml` 与
`config/robots/*.yaml`，不是示意值。

![habitat 预设里各传感器的发布频率](images/fig_autosim_rates.png)

左边是 `habitat.yaml` 里几个 `rate_hz` 的量级对比：IMU 200 Hz、推进 50 Hz、视觉与激光
15 Hz、地图重发 1 Hz——差两个数量级。右边是四个容易忽略的设定。

## 配置怎么组织

| 位置 | 内容 |
|---|---|
| `config/{habitat,fake,isaac,mujoco,gzsim}.yaml` | 五个后端预设 |
| `config/robots/*.yaml` | 7 个机器人描述，与 `robot/profiles.py` 的 profile 配合 |
| `config/scenes/*.yaml` | 场景清单，一个场景一个文件（当前 10 个） |
| `config/scenarios/` | 场景与任务的组合：行人、覆盖、hunav |
| `config/mujoco/*.xml` · `config/gzsim/*.sdf` | 外部引擎的场景文件 |
| `config/manip_mujoco.yaml` 等 | MuJoCo 机械臂与运控示例组合 |
| `usd/`（仓库根，不在 config 下） | Isaac 资产 |

`habitat.yaml` 用 `extends: scenes/kEZ7cmS4wCh.yaml` 把场景拼进来；预设负责后端与传感器，
场景文件负责几何。其余预设同样按「预设覆盖场景」的顺序合成。

## 五个预设

| 预设 | `backend` | 物理与步进 | 适用 |
|---|---|---|---|
| `fake.yaml` | `fake` | 一阶差速加场景地图 | 流水线联调，秒级起停 |
| `habitat.yaml` | `habitat` | 导航网格约束，无刚体 | 室内场景与定位 |
| `isaac.yaml` | `isaac` | Kit + PhysX 刚体 | 接触、摩擦与行人 |
| `mujoco.yaml` | `mujoco` | `mj_step` 加 mocap 位姿 | MJCF 模型、关节臂与离屏 RGB-D |
| `gzsim.yaml` | `gzsim` | 无头 `ign gazebo` server | Gazebo SDF 世界与 ROS 资产复用 |

`fake` 还要求 `scenario.enabled: true`，否则校验期报
`habitat.backend=fake requires habitat.scenario.enabled`。`mujoco` 与 `gzsim` 默认把
`scenario` 的占据栅格编译成墙盒；把 `habitat.path` 指向 `.xml`（MuJoCo）或 `.sdf` / `.world`
（Gazebo）时，改为直接加载该场景，并用墙盒重新栅格化 `/map`。

## 频率与时序

`habitat.yaml` 的取值：

| 键 | habitat 取值 | 含义 |
|---|---|---|
| `control_hz` | 50.0 | 仿真推进步率 |
| `watchdog_sec` | 0.5 | 超过该时长没有 `/cmd_vel` 就把速度归零 |
| `sensors.imu.rate_hz` | 200.0 | IMU |
| `sensors.lidar_2d.rate_hz` | 15.0 | 二维激光 |
| `sensors.camera.rate_hz` | 15.0 | 图像与深度 |
| `map.rate_hz` | 1.0 | GT 占据栅格重发 |

视觉为什么不是 30 Hz：`habitat.yaml` 的注释写着 Habitat 渲染单帧 20–40 ms，30 Hz 会压垮传感
worker。症状是画面卡顿而 `/scan` 仍稳定在 15 Hz。其余预设沿用同一组频率，只有两处不同：
`isaac.yaml` 的相机为 30 Hz；`mujoco.yaml` 与 `gzsim.yaml` 的物理子步长分别是 0.002 s 与
0.004 s，控制步率仍是 50 Hz。

## 噪声的缺省值

以 `habitat.yaml` 为例：

| 源 | 缺省 | 说明 |
|---|---|---|
| `lidar_2d.noise` | 0.0 | 测距无高斯噪声 |
| `camera.noise.depth` | 0.0 | 深度无噪声 |
| `odom.noise` | 0.0 | slam 模式下里程计与真值对齐 |
| `imu.noise.gyro` / `accel` | 0.01 / 0.05 | 唯一带噪声的传感器 |
| `imu.noise.gyro_bias` / `accel_bias` | 0.001 / 0.01 | 启动时抽一次常值偏置 |

`fake`、`mujoco` 与 `gzsim` 的噪声缺省全为 0；`isaac` 与 `habitat` 一样只给 IMU 加噪。
加噪是主动选项。默认的仿真会「太干净」——直线能走成直线，激光没有抖动，算法在仿真里通过不代表
在真机上通过。

## IMU 是合成的

除 `isaac` 优先读取挂载的 PhysX IMU 外，其余后端都没有物理 IMU。Runner 按运动学合成比力：
重力按 REP-145 的 z 分量叠加，水平姿态下 $f_z = a_z + g$；`gravity: 0` 就退化成纯运动学 IMU。

所以陀螺与加速度的「物理一致性」是按模型拼的，不是刚体积分出来的。用它验证估计器没问题，
用它验证 IMU 噪声模型则不合适。

## 坐标链

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["map"] --> B["odom"]
  B --> C["base_footprint"]
  C --> D["base_link"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,D process
  class A,B data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`odom.child_frame` 是 **`base_footprint`**，不是 `base_link`。链上少一层，RViz 里 `base_link`
以下的传感器全都会找不到父帧。

## 接入新场景

| 步骤 | 内容 | 判据 |
|---|---|---|
| 1 | 准备资产（GLB / USD / MJCF / SDF） | 文件能被对应后端打开 |
| 2 | 在 `config/scenes/` 新建一个 yaml | 名字与场景 id 一致 |
| 3 | 预设里 `extends` 引用它，或命令行传 `-s` | 启动时不再报缺场景 |
| 4 | 核对原点与出生位姿 | 机器人在空地上，不在墙里 |

第四步最关键：原点偏 1 m，机器人生成在墙里，表现是「一起步就碰撞」。先跑 `--check-config`
能提前发现配置缺项。MuJoCo 与 Gazebo 后端若发现 YAML 出生格被占据，会自动挪到最近空闲格
（`ensure_lidar_spawn`），但挪动本身仍应写进场景核对项。

## 接入新机器人

| 步骤 | 内容 | 注意 |
|---|---|---|
| 1 | 写 `config/robots/<name>.yaml` | 与 `robot/profiles.py` 的 profile 对应 |
| 2 | 在 profile 里登记 URDF / USD | 关节机器人若只有 URDF，Isaac 会拒绝 |
| 3 | 指定 `sensor_frames` 三个帧名 | 必须与 URDF 一致 |
| 4 | 验证频率与坐标系 | `autolink channel hz /scan` 与 TF 树 |

第二步的坑见[车辆抽象与舞台](08_vehicle_stage.md)：`articulated=True` 但 `usd_robot` 为空，
Isaac 后端会在校验期直接失败。

## 参数

`scripts/run.py` 是包装脚本，参数与 `python -m autosim` 一致：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-b` / `--backend` | choices，未给时 `habitat` | 选基座配置 `config/{backend}.yaml` | 选 `isaac` 但没装 Isaac 时启动即失败 |
| `-c` / `--config` | FilePath，未给时 `config/{backend}.yaml` | 直接指定基座 YAML | 给了它之后 `-b` 被忽略，容易误以为换了后端 |
| `-m` / `--mode` | choices `nav`/`slam`，未给时取配置里的值 | `nav` 发真值地图，`slam` 由定位持有 `map→odom` | 选错会与定位抢 `map→odom`，表现为位姿跳变 |
| `-s` / `--scene` | str，未给时取配置里的 `kEZ7cmS4wCh` | 场景名、场景 YAML、场景文件路径或 `empty` | 名字不存在时启动报找不到资源 |
| `-r` / `--robot` | str，未给时取配置里的 `turtlebot3` | 机器人名或机器人 YAML 路径 | 与场景尺度不符时机器会陷进地面或悬空 |
| `-p` / `--people` | str，未给时取配置里的关闭 | `0`/`1` 开关，不是人数；人数在场景配置里 | 当成人数填 5 会被解析拒绝 |
| `-l` / `--list` | flag | 列出可用后端、模式、场景与机器人后退出 | 无副作用 |
| `--check-config` | flag | 校验合成后的配置与每个引用资源，不启引擎 | 资源缺失只有到这里才会暴露 |
| `--print-config` | flag | 打印合成后的配置 YAML 后退出 | 想知道最终生效值就先跑它 |

同名环境变量 `BACKEND` / `MODE` / `SCENE` / `ROBOT` / `PEOPLE` 可以替代命令行。
`scripts/run.py` 额外把 `turtlebot3`、`tb3`、`burger`、`go2`、`g1` 这些别名换成完整 profile
名；直接用 `python -m autosim` 时要写完整 profile 名。脚本分工：

| 脚本 | 作用 |
|---|---|
| `scripts/run.py` | 启动仿真 |
| `scripts/teleop.py` | 键盘遥控（另开终端） |
| `scripts/stop.py` | 停止当前实例 |

先看有哪些可选项，再启动；停止用独立脚本，避免直接 kill 进程留下实例锁：

```bash
autosim --list
autosim -b fake                       # 最快的一条闭环
autosim -b mujoco -m nav              # MJCF 场景 + mj_ray / 离屏 RGB-D
autosim -b gzsim -m nav               # Gazebo Sim 无头 server
python3 scripts/stop.py               # 停当前实例
```

## 最小配置示例

场景文件只写后端路径，根目录用环境变量覆盖：

```yaml
# autosim/config/scenes/17DRP5sb8fy.yaml
habitat:
  path: ${AUTOSIM_SCENE_ROOT:-/workspace/autonomy/src}/17DRP5sb8fy/17DRP5sb8fy.glb
```

机器人文件继承 `_base.yaml`，只写差异项：

```yaml
# autosim/config/robots/turtlebot3_burger.yaml
extends: _base.yaml
habitat:
  robot:
    profile: turtlebot3_burger
    wheel_separation: 0.160
    wheel_radius: 0.033
    max_linear: 0.5
    max_angular: 1.0
  sensors:
    camera:
      hfov_deg: 90.0
      frame: camera_link
      axes: body
    imu:
      frame: imu_link
```

`profile` 要与 `robot/profiles.py` 里登记的 profile 同名；`axes: body` 表示 URDF 的 x 前 y 左
z 上，不是光学坐标系。

## 与真机共用配置

| 项 | 仿真 | 真机 |
|---|---|---|
| 通道名 | 相同 | 相同 |
| 坐标系 | 相同 | 相同 |
| 摩擦、噪声、延迟 | 简化或为零 | 现场标定 |

前两行是迁移的基础：通道名与坐标系一致，上层代码不用改。第三行必须重标——这也是为什么仿真通过
不能替代真机验证。

## 失败模式

| 现象 | 原因 | 判据 |
|---|---|---|
| 启动即报缺场景 | 没开 `scenario.enabled` 但用了 fake | 报错文本里写着 requires |
| 机器人出生在墙里 | 场景原点或出生位姿错 | 第一帧就在碰撞体内部 |
| 画面卡而激光正常 | 渲染跟不上，传感 worker 被压 | 降相机 `rate_hz` |
| 感知「太准」 | 噪声缺省全 0 | 看 YAML 里的 noise 字段 |
| 传感器点云堆原点 | `odom.child_frame` 少一层 | TF 树里缺 `base_footprint` |
| `mujoco` 报缺包 | 没装 MuJoCo extra | 安装 `autosim[mujoco]` |
| `gzsim` 找不到 `ign` | 不可执行的 Gazebo CLI 不在 PATH | 安装 ignition-fortress 后核对 `which ign` |

## 失效条件

| 条件 | 后果 |
|---|---|
| `fake` 未开 scenario | 校验期失败 |
| 相机 `rate_hz` 设 30 | 渲染排队，画面卡顿 |
| 依赖缺省噪声做鲁棒性结论 | 结论只在干净数据上成立 |
| `child_frame` 写成 `base_link` | TF 链断在里程计 |
| 在 `mujoco` 里把期望的 `block_motion` 当成默认值 | 默认不拦截越界位移，需显式设 `mujoco.block_motion` |

## 小结

五个预设的差别在物理、场景格式与外部引擎；同一份 YAML 里传感器频率差两个数量级（200 / 50 / 15 / 1 Hz）。
噪声缺省全为零，IMU 由 Runner 合成，坐标链必经 `base_footprint`。接新场景先选对后端与资产格式，
接新机器人看 `usd_robot` 与 `sensor_frames`。

## 延伸阅读

- 后端与机器人清单：[仿真概览](01_overview.md)
- 外部引擎细节：[Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md)
- 车辆抽象与 USD 闸门：[车辆抽象与舞台](08_vehicle_stage.md)

接下来读：[仿真架构](05_architecture.md)。
