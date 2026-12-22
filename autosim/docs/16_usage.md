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

## 5. 遥控提示

五个机器人档案都订 `/cmd_vel`。默认 Autolink `TwistStamped`；上游用裸 `geometry_msgs/Twist` 时，在机器人 YAML 设 `robot.cmd_vel_type: twist`。

`/autosim/status` 可看各流频率与丢帧。
