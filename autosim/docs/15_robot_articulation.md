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

后端边界：`habitat` 支持全部档案与关节控制；`mujoco` 支持 URDF 档案的关节运动学（仍是运动学，不做完整刚体动力学）；`fake` 与 `gzsim` 只驱动 kinematic 底盘，启动时自动关闭关节输入与 `/joint_states`，`/cmd_vel` 照常可用；`isaac` 要求 `usd_robot`，只有 turtlebot3_burger 与 husky 提供 USD。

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
python -m autosim.robot.viewer --profile google_robot --list
```

导出一张姿态图：

```bash
python -m autosim.robot.viewer --profile google_robot \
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

活动关节发布 `/joint_states`，并在 `/tf` 上更新；固定关节进 `/tf_static`。`/robot_description` 发布带相对 mesh 路径的 URDF XML。

## 传感器挂载

每个档案的 `config/robots/<profile>.yaml` 决定默认传感器：

| 档案 | 默认传感器 |
|------|------------|
| `google_robot` | RGB-D、双目、IMU、里程计、8 路 ToF + 2 路 cliff、第三人称、关节状态 |
| `turtlebot3_burger` / `husky` | RGB-D、2D 激光、IMU、里程计、第三人称 |
| `unitree_go2` / `unitree_g1` | RGB-D、2D 激光、IMU、里程计、第三人称、关节状态 |
| `panda` / `test_arm` | RGB-D（panda）、里程计、关节状态 |

可选传感器在 YAML 里逐项打开：`stereo`（双目，仅 Habitat）、`range`（ToF/cliff，仅 Habitat）、`cameras` + `panorama`（六相机环视与全景，仅 Habitat，默认关闭）、`topdown`、`chase`、`semantic_enabled`。后端不支持时会自动关闭，`--check-config` 的传感器摘要会列出实际打开的项。

## 接入 autosim bridge

为每个模型提供 `config/robots/<profile>.yaml`。启动仿真和键盘控制（w/x 前后，a/d 转向，空格/s 停止）：

```bash
SCENE=empty ROBOT=unitree_go2 scripts/run.py both
```

也可以只启动仿真：`scripts/run.py sim --scene empty --robot unitree_go2`。
