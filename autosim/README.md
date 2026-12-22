# autosim

多后端**传感器–执行器桥**：经 Autolink 发传感、订 `/cmd_vel`，并同步 TF / 时钟 / 可选真值地图。  
不实现定位 / 导航 / 地图 RPC。

![Isaac Sim + Autoviz](images/isaac.gif)

---

## 30 秒上手

在仓库根 `/workspace/autonomy`：

```bash
# 默认：habitat + slam + kEZ7cmS4wCh + turtlebot3
python3 src/autonomy/autosim/scripts/run.py

# 另开终端遥控 / 停止
python3 src/autonomy/autosim/scripts/teleop.py
python3 src/autonomy/autosim/scripts/stop.py

# 可选名称
python3 src/autonomy/autosim/scripts/run.py -l
```

常用覆盖：

```bash
# Fake / MuJoCo / Gazebo Sim / Isaac / 换场景机器人
python3 src/autonomy/autosim/scripts/run.py -b fake
python3 src/autonomy/autosim/scripts/run.py -b mujoco -m nav
python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav
ISAACLAB_PATH=/workspace/isaaclab \
  python3 src/autonomy/autosim/scripts/run.py -b isaac -m nav
python3 src/autonomy/autosim/scripts/run.py -m nav -s empty -r google_robot

# 行人（需先 download_humanoids）
python3 src/autonomy/autosim/scripts/run.py -m nav -p 1

# 启动前自检（不启引擎）
python3 src/autonomy/autosim/scripts/run.py -s empty -r google_robot --check-config
```

---

## 参数

| 短 | 长 | 默认 | 取值 |
|----|----|------|------|
| `-b` | `--backend` | `habitat` | `habitat` · `fake` · `isaac` · `mujoco` · `gzsim` |
| `-m` | `--mode` | `slam` | `nav`（发 GT `/map`）· `slam`（定位管 map→odom） |
| `-s` | `--scene` | `kEZ7cmS4wCh` | 场景名 · `empty` · `.glb` 路径 |
| `-r` | `--robot` | `turtlebot3` | `turtlebot3` · `unitree_go2` · `google_robot` … |
| `-p` | `--people` | `0` | `0` / `1` |
| `-c` | `--config` | `config/{backend}.yaml` | 自定义基座 YAML |
| `-l` | `--list` | — | 列出 backends / scenes / robots |

也可用环境变量：`BACKEND` · `MODE` · `SCENE` · `ROBOT` · `PEOPLE`。

**传感器不写在命令行里。** 改 `config/{backend}.yaml` 或 `config/robots/<profile>.yaml` 的 `habitat.sensors.*`。

---

## 脚本

| 脚本 | 作用 |
|------|------|
| [`scripts/run.py`](scripts/run.py) | 启仿真 |
| [`scripts/teleop.py`](scripts/teleop.py) | 键盘遥控（另开终端） |
| [`scripts/stop.py`](scripts/stop.py) | 停当前实例 |

`scripts/run.sh` 只是转发到 `run.py`。

---

## 文档

| 想了解… | 去看 |
|---------|------|
| 配置字段 / 选择器 | [05 配置](docs/05_configuration.md) |
| 话题名 | [06 话题](docs/06_topics.md) |
| 配方与遥控细节 | [16 使用](docs/16_usage.md) |
| Atlas 联调 | [13 Atlas](docs/13_atlas_validation.md) |
| Isaac / 行人 / 机器人 | [07](docs/07_isaac.md) · [14](docs/14_habitat_humanoids.md) · [15](docs/15_robot_articulation.md) |
| 排错 | [10](docs/10_troubleshooting.md) |

完整索引：[docs/README.md](docs/README.md)

---

## 安装（摘要）

```bash
cd src/autonomy/autosim
pip install -e ".[dev]"             # 测试
pip install -e ".[habitat,dev]"     # Habitat
pip install -e ".[mujoco,dev]"      # MuJoCo
# Gazebo Sim：系统安装 ignition-fortress（`ign gazebo`）
pip install -e ".[isaac,dev]"       # Isaac extras（仍需 Kit 环境）
```

`colcon build` 且 `BUILD_AUTOSIM=ON`（默认）时会 `pip install -e autosim`。
