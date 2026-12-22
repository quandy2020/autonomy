# 16 · 详细使用指南

面向日常运行：选择场景、机器人，启动 / 遥控 / 停止，并接入 Autoviz。  
字段级说明见 [05 配置](05_configuration.md)，通道表见 [06 话题](06_topics.md)。

> 路径约定：以下命令默认在 `/workspace/autonomy` 执行。

最短路径（默认 `habitat` + `slam` + `kEZ7cmS4wCh` + `turtlebot3`）：

```bash
cd /workspace/autonomy
src/autonomy/autosim/scripts/run.py              # 默认
src/autonomy/autosim/scripts/run.py -l           # 列出可选
src/autonomy/autosim/scripts/run.py -s 17DRP5sb8fy -r unitree_go2
src/autonomy/autosim/scripts/teleop.py           # 另开终端
src/autonomy/autosim/scripts/stop.py
```

| 相关 | 链接 |
|------|------|
| 配置字段 | [05](05_configuration.md) |
| 话题 | [06](06_topics.md) |
| 机器人 / 关节 | [15](15_robot_articulation.md) |
| 地图 / Autoviz | [08](08_map_and_viz.md) |
| 排错 | [10](10_troubleshooting.md) |

---

## 1. 运行位置与前置条件

默认在 SpaceHero 容器内、工作区根目录执行：

```bash
docker exec -it SpaceHero bash
cd /workspace/autonomy
```

`scripts/run.py` 会准备 `PYTHONPATH`、`LD_LIBRARY_PATH`、Autolink 路径和 Python 解释器。推荐始终通过它启动。

```bash
src/autonomy/autosim/scripts/run.py -l
src/autonomy/autosim/scripts/stop.py   # 锁文件 /tmp/autosim.lock
```

---

## 2. 脚本

| 脚本 | 用途 |
|------|------|
| `scripts/run.py` | 启仿真 |
| `scripts/teleop.py` | 键盘遥控（需 TTY） |
| `scripts/stop.py` | 停当前实例 |

```bash
src/autonomy/autosim/scripts/run.py -h
src/autonomy/autosim/scripts/run.py --check-config
src/autonomy/autosim/scripts/run.py --print-config
```

---

## 3. 选择器

| 短 | 长 | 默认 |
|----|----|------|
| `-b` | `--backend` | `habitat` |
| `-m` | `--mode` | `slam` |
| `-s` | `--scene` | `kEZ7cmS4wCh` |
| `-r` | `--robot` | `turtlebot3` |
| `-p` | `--people` | `0` |

**传感器不走 CLI**，改 YAML 的 `habitat.sensors.*`。

```bash
src/autonomy/autosim/scripts/run.py -b fake
src/autonomy/autosim/scripts/run.py -b mujoco -m nav
src/autonomy/autosim/scripts/run.py -b gzsim -m nav
src/autonomy/autosim/scripts/run.py -m nav -s empty -r google_robot
src/autonomy/autosim/scripts/run.py -m nav -p 1
```

---

## 4. Autoviz

```bash
# 另开终端
autoviz   # 或带 atlas.autoviz 配置
```

Fixed Frame 通常选 `map`。Atlas 联调见 [13](13_atlas_validation.md)。

---

## 5. 控制入口

七个机器人档案都订阅 `/cmd_vel`。默认 Autolink `TwistStamped`；上游用裸 `geometry_msgs/Twist` 时，在机器人 YAML 设 `robot.cmd_vel_type: twist`。

| 入口 | 通道 | 适用 |
|------|------|------|
| 底盘速度 | `/cmd_vel` | 全部 7 个档案 |
| 关节位置 | `/joint_commands`（JointState） | google_robot、unitree_g1、unitree_go2、test_arm、panda |
| 机械臂轨迹 | `/arm_controller/joint_trajectory` | test_arm、panda |
| 夹爪轨迹 | `/gripper_controller/joint_trajectory` | panda |
| 搬运目标 | `/autosim/object_pose`（TransformStamped） | panda / 操作场景 |

关节控制只在 `habitat` 与 `mujoco` 生效。`fake` 与 `gzsim` 没有关节 plant，启动时会自动关闭关节输入与 `/joint_states`，底盘仍可用 `/cmd_vel` 驱动；`--check-config` 的 `sensors=` 摘要会列出实际打开的通道。

键盘遥控：

```bash
src/autonomy/autosim/scripts/teleop.py
```

w/x 前后，a/d 转向，空格/s 停止。

---

## 6. 传感器配置

传感器不走 CLI，改 `config/{backend}.yaml` 或 `config/robots/<profile>.yaml` 的 `habitat.sensors.*`。默认组合以档案为准，常用块：

| 块 | 主要键 | 默认 |
|----|--------|------|
| `camera` | `width/height/hfov_deg/rate_hz/rgb_channel/depth_channel` | 开 |
| `lidar_2d` | `num_beams/range_max/rate_hz/noise` | 开 |
| `lidar_3d` | `num_rings/range_max/rate_hz` | 关 |
| `imu` | `rate_hz/gravity/noise` | 开 |
| `odom` | `noise/child_frame` | 开 |
| `stereo` | `baseline_m/left_frame/right_frame` | 仅 google_robot |
| `range` | `sensors: {frame: {channel, cone_deg, samples}}` | 仅 google_robot |
| `cameras` / `surround` | `count/hfov_deg/radius_m/sensor_height` | 关 |
| `panorama` | `width/height/xyz/channel` | 关 |
| `chase` | `distance_m/height_m/hfov_deg` | 按档案 |
| `topdown` | `mode/ortho_scale/height_m` | 关 |
| `joint_states` | `channel/frame` | 关节档案开 |

六相机环视与全景（Habitat，默认关闭；CPU 上每帧 640×360 RGB 约 2 s）：

```yaml
habitat:
  sensors:
    surround:
      enabled: true       # 用 sensors="surround" 或改这里
      count: 6
      hfov_deg: 120.0
      width: 640
      height: 360
      radius_m: 0.4
      sensor_height: 1.2
      topic_prefix: /surround
    panorama:
      enabled: true
      channel: /surround/panorama
      width: 1920
      height: 960
      xyz: [0.0, 0.0, 1.2]
```

输出 `/surround/{front,front_left,rear_left,rear,rear_right,front_right}/image_raw`、对应 `camera_info`，以及 `/surround/panorama`。`surround.enabled: false` 时整块跳过，不建 writer。

`stereo` 与 `range` 目前只在 Habitat 生效；换到 fake / mujoco / gzsim / isaac 时会自动关闭。

---

## 7. 数据采集（LeRobot v2.1）

`habitat.dataset.enabled: true` 后，teleop 或策略闭环会按 `fps` 采样，写 `data/chunk-*/episode_*.parquet`、`videos/` 与 `meta/`。字段与完整配置见 [11 数据采集](11_dataset.md)。

```yaml
habitat:
  dataset:
    enabled: true
    root: datasets/fake_demo
    repo_id: autosim/fake_demo
    task: navigate
    fps: 10.0
    episode_frames: 200
```

快速验证用 `-b fake` 录一段，再检查 `meta/episodes.jsonl` 与 `videos/` 是否成对出现。

---

## 8. 动态人体与 HuNav

- Habitat：`-p 1` 打开 TrackVLA 风格 SMPL-X 动态人体，配置见 [14](14_habitat_humanoids.md)。
- Isaac：`-p 1` 打开 HuNav，发布 `/hunav/agents`，配置见 [12](12_hunav_isaac.md)。

```bash
src/autonomy/autosim/scripts/run.py -b habitat -m nav -p 1
```

两类人体都只是场景中的动态障碍，不改变 `/cmd_vel` 与传感器契约。

---

## 9. 查看器与状态诊断

```bash
# 浏览器查看器：关节滑块 + 底盘按钮
scripts/run_robot_viewer.sh --profile google_robot --host 0.0.0.0 --port 8765

# 只列关节
python -m autosim.robot.viewer --profile unitree_g1 --list
```

`/autosim/status`（`DiagnosticArray`）逐流报告发布频率、丢帧、编码延迟与控制循环超时。排查「话题有但很慢」「画面卡顿」时先看它；当前 Autolink 缺少 `diagnostic_msgs` 时会跳过该通道并打印警告。

---

## 10. 常用配方

```bash
# 七个档案逐个快速起停（fake 无渲染）
for r in turtlebot3_burger husky google_robot unitree_go2 unitree_g1 test_arm panda; do
  src/autonomy/autosim/scripts/run.py -b fake -m nav -s empty -r $r --check-config
done

# Habitat 看真实场景 + 人形
src/autonomy/autosim/scripts/run.py -b habitat -m nav -s 17DRP5sb8fy -r unitree_g1

# MuJoCo 机械臂轨迹
src/autonomy/autosim/scripts/run.py -b mujoco -m nav -s empty -r panda
```
