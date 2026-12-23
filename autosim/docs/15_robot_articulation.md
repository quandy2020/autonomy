# Habitat 中的机器人模型与自由度控制

机器人资源位于 `robot/<profile>/`，每个目录包含 URDF、引用的展示 mesh、来源记录 `source.json` 和上游许可证（如有）。当前有 7 个档案：轮式 TurtleBot3 Burger 与 Clearpath Husky，Google 移动操作机器人，宇树 G1 人形与 Go2 四足，以及 Panda、test_arm 两条机械臂。每个档案独立存放，`config/robots/<profile>.yaml` 负责把它接到通道上。

| 相关 | 链接 |
|------|------|
| 详细使用 | [16](16_usage.md) |
| 配置 | [05](05_configuration.md) |
| 通道 | [06](06_topics.md) |

## 档案与控制入口

| 档案 | 类别 | 活动关节 | USD | 底盘入口 | 关节入口 |
|------|------|----------|-----|----------|----------|
| `turtlebot3_burger` | 差速轮式 | 2 continuous | 有 | `/cmd_vel` | — |
| `husky` | 四轮差速 | 4 continuous | 有 | `/cmd_vel` | — |
| `google_robot` | 移动操作 | 15（4 轮 + 11 关节） | 无 | `/cmd_vel` | `/joint_commands` |
| `unitree_go2` | 四足 | 12 revolute | 无 | `/cmd_vel` | `/joint_commands` |
| `unitree_g1` | 人形 | 29 revolute | 无 | `/cmd_vel` | `/joint_commands` |
| `test_arm` | 简化机械臂 | 2 revolute | 无 | `/cmd_vel` | `/joint_commands`、`/arm_controller/joint_trajectory` |
| `panda` | 七轴机械臂 | 9（7 revolute + 2 prismatic） | 无 | `/cmd_vel` | `/joint_commands`、`/arm_controller/joint_trajectory`、`/gripper_controller/joint_trajectory` |

七个档案都订阅 `/cmd_vel`：`articulated=False` 的轮式底盘直接做差速积分；`articulated=True` 的模型把 `/cmd_vel` 当作底盘运动学指令，移动整机，关节姿态另走上表的关节入口。Panda 还接受 `/autosim/object_pose`，把目标物放到指定位姿。

后端边界：`habitat` 支持全部档案、关节控制与视觉步态；`mujoco` 驱动 URDF 档案的关节运动学，但步态只在 Habitat 的 URDF plant 上实现，其他后端启动时自动把 `robot.gait.enabled` 关掉；`fake` 与 `gzsim` 只驱动 kinematic 底盘，关节输入、`/joint_states` 与步态一并关闭，`/cmd_vel` 照常可用；`isaac` 要求 `usd_robot`，只有 turtlebot3_burger 与 husky 提供 USD。

## 查看与操作

在已有 SpaceHero 容器中运行：

```bash
docker exec -it \
  -w /workspace/autonomy/src/autonomy/autosim \
  SpaceHero scripts/run_robot_viewer.sh \
  --profile google_robot --host 0.0.0.0 --port 8765
```

浏览器访问 `http://192.168.66.124:8765`。顶部型号选择可在同一 Habitat 场景中切换机器人。查看器也订阅 `/cmd_vel`，页面上按住前进/后退/左转/右转按钮即可控制；松开停止。深灰背景便于看清黑色小腿和脚部。右侧为所有关节的滑块和数值输入，支持重置姿态、调整观察方位、仰角和距离。图像由 Habitat-Sim 渲染，浏览器只是显示画面和传送控制命令。默认监听 `127.0.0.1`；上述 LAN 示例依赖容器使用 host 网络。

使用 `--profile unitree_g1` 查看人形机器人，使用 `--profile unitree_go2` 查看四足机器人，`--profile panda` 查看机械臂。`--scene /path/to/scene.glb` 可加载已有 Habitat 场景。

无需启动 Habitat 即可查看关节清单：

```bash
scripts/run_robot_viewer.sh --profile google_robot --list
```

导出一张姿态图：

```bash
scripts/run_robot_viewer.sh --profile google_robot \
  --joint joint_elbow=0.6 --joint joint_head_pan=0.3 \
  --output /tmp/google_robot.png
```

## 关节控制

三条输入按优先级从低到高：`/joint_commands`（`JointState`，位置目标）、`/arm_controller/joint_trajectory`（`JointTrajectory`，按时间插值）、`/gripper_controller/joint_trajectory`（只动夹爪，不清机械臂目标）。

位置目标的 `max_step` 限制每拍最大增量，`timeout_sec` 到期后按 `mode: hold` 保持当前姿态；`mode: home` / `zero` 可回到初始或零位。mimic 关节由 `complete_positions()` 递归补齐，夹爪两指不必分别下发。

`/joint_commands` 由任意节点发布 `JointState` 即可；仓库没有内置关节遥操作脚本。轨迹接口与 automanip 的 MoveIt 风格接口一致，可直接接 `MoveGroup` 客户端。MuJoCo + Autoviz 的 Panda 柜桌演示见 [automanip/docs/mujoco_panda_demo.md](../../automanip/automanip/docs/mujoco_panda_demo.md)：

```bash
python3 src/autonomy/autosim/scripts/run_manip_demo.py
```

Go2 上下楼梯 + DreamWaQ++ `policy_controller` ONNX（C++）+ Autoviz：

```bash
python3 src/autonomy/autosim/scripts/run_dreamwaq_demo.py
```

活动关节发布 `/joint_states`，并在 `/tf` 上更新；固定关节进 `/tf_static`。`/robot_description` 发布带相对 mesh 路径的 URDF XML。

## 视觉步态（`/cmd_vel` 驱动双腿）

G1 与 Go2 原先只移动整机，双腿保持一个冻结姿态，走起来像滑行。`robot.gait` 打开后腿按速度做周期摆动：Go2 用对角小跑（trot），G1 用左右交替步态（alternating）。这是运动学摆动，不是平衡控制或强化学习策略——底盘仍由平面 plant 积分，脚不参与受力，所以不会摔倒，也没有真实足地接触。

```yaml
habitat:
  robot:
    gait:
      enabled: true
      style: trot            # trot（四足）| alternating（人形）
      frequency_hz: 2.0      # 步频
      stride_rad: 0.26       # 髋/肩摆幅（rad）
      knee_rad: 0.30         # 抬腿幅度（rad）
      hip_roll_rad: 0.04     # 四足髋侧摆
      arm_swing_rad: 0.10    # 人形摆臂
      ramp_sec: 0.30         # 起步/停步渐入时间
      speed_ref: 0.60        # 达到满幅度对应的线速度（m/s）
      turn_ref: 1.4          # 达到满幅度对应的角速度（rad/s）
```

上表两个核心数字由几何推出来，不靠试：不打滑要求 `θ = v·δ/(2fR)`，R 是髋（肩）俯仰轴到足端的力臂；步频取倒立摆尺度 `f = k·√(g/L)`，L 是骨盆到足底的腿长。G1 因为髋轴在骨盆下方 0.103 m、踝俯仰又反向补偿 0.018 m，`R=0.631 m` 比 `L=0.752 m` 短 16%，用腿长算摆幅会少走 16% 的脚程。URDF 正向运动学给出 Go2 `L=R=0.291 m`、G1 `L=0.752 m / R=0.631 m`，`scripts/check_gait_physics.py` 把配置和实际周期双重对账，`tests/test_gait_physics.py` 把它接进 pytest。改站姿或 `speed_ref` 之后要重跑脚本；推导过程与取值依据见 [17 参数来历](17_gait_derivation.md)。命令速度超过 `speed_ref` 后摆幅到顶，步频按速度线性上升（4 倍封顶），支撑脚仍然不打滑。

行为约定：

- 幅度按实测速度爬升；`/cmd_vel` 超时（`watchdog_sec`）后速度回落，步态收小并回到 `joint_positions` 的站姿，只发一次归位目标。
- 关节角叠加在 `joint_positions` 站姿上，再夹到 URDF 限位内，所以站姿要给腿留行程。G1 默认 `hip_pitch=-0.12 / knee=0.26 / ankle_pitch=-0.14`，Go2 默认 `thigh=0.82 / calf=-1.64`。
- `/joint_commands` 里出现过的关节由人工接管，步态跳过它们；两者可以同时用（手动摆臂 + 自动走腿）。
- `style` 与 URDF 关节名绑定：`trot` 需要 `FL/FR/RL/RR_{hip,thigh,calf}_joint`，`alternating` 需要 `{left,right}_{hip_pitch,knee,ankle_pitch,shoulder_pitch}_joint`；名字对不上时 `Config` 直接报错，不会静默不动。
- `fake` / `gzsim` 没有关节 plant，启动时 `gait.enabled` 自动置 false；`habitat` 与 `mujoco` 生效。

只关步态、保留手动关节控制：

```yaml
habitat:
  robot:
    gait: {enabled: false}
```

## 相机光学坐标系

`camera.axes: body` 表示 `camera.frame` 是 URDF 机体 link（x 前、y 左、z 上）。图像像素本身是光学约定（x 右、y 下、z 前），所以再设 `camera.optical_frame` 后：

- `/camera/rgb/image_raw`、`/camera/depth/image_raw`、`/camera/camera_info` 的 `header.frame_id` 用光学帧；
- `/tf_static` 增发 `camera.frame → optical_frame`，旋转 `rpy=(-π/2, 0, -π/2)`，与 Google URDF 的 `camera_center_optical_frame` 一致；
- 深度点云（`depth_points_channel`）与 FOV marker 仍在机体帧，因为点已转回 REP-103 轴。

G1 用 `d435_link → d435_optical_frame`，Go2 用 `front_camera → front_camera_optical_frame`。Google 的 URDF 自带光学帧，`camera.frame` 直接写 `camera_center_optical_frame` 即可，不用再填 `optical_frame`。

## 传感器挂载

每个档案的 `config/robots/<profile>.yaml` 决定默认传感器。下表是 Habitat 下的默认组合；`stereo` 与 `range` 仅 Habitat 生效，fake / mujoco / gzsim 启动时会自动关闭：

| 档案 | 默认传感器 |
|------|------------|
| `google_robot` | RGB-D、双目、IMU、里程计、8 路 ToF + 2 路 cliff、第三人称、关节状态 |
| `turtlebot3_burger` / `husky` | RGB-D、2D 激光、IMU、里程计、第三人称 |
| `unitree_go2` / `unitree_g1` | RGB-D、2D 激光、IMU、里程计、第三人称、关节状态 |
| `panda` / `test_arm` | RGB-D（panda）、里程计、关节状态 |

可选传感器在 YAML 里逐项打开：`stereo`（双目，仅 Habitat）、`range`（ToF/cliff，仅 Habitat）、`cameras` + `panorama`（六相机环视与全景，仅 Habitat，默认关闭）、`topdown`、`chase`、`semantic_enabled`。后端不支持时会自动关闭，`--check-config` 的传感器摘要会列出实际打开的项。

## 接入 autosim bridge

为每个模型提供 `config/robots/<profile>.yaml`。以下命令在 `/workspace/autonomy` 执行；仿真与遥控是两个进程，各开一个终端。

终端一，启动仿真：

```bash
SCENE=empty ROBOT=unitree_go2 \
  src/autonomy/autosim/scripts/run.py
```

终端二，启动键盘遥控（w/x 前后，a/d 转向，空格/s 停止）：

```bash
src/autonomy/autosim/scripts/teleop.py
```
