# 03 · 快速开始

从工作区根目录启动；Isaac 需用 `scripts/run.py`（自动切换 Isaac Lab Python）。

| 相关 | 链接 |
|------|------|
| 配置 | [05](05_configuration.md) |
| 详细使用 | [16](16_usage.md) |
| Isaac | [07](07_isaac.md) |
| 排错 | [10](10_troubleshooting.md) |

---

## 1. 依赖

| 项 | 说明 |
|----|------|
| 必需 | `numpy`、`PyYAML`、`protobuf`、`autolink` / `automsgs` Python |
| Fake | 无额外引擎 |
| Habitat | `pip install -e ".[habitat]"`（`habitat-sim`） |
| Isaac | 容器内 `/workspace/isaaclab` + Omniverse；`pip install -e ".[isaac]"` 仅文档化 extras |

构建包（可选）：

```bash
colcon build --packages-select autonomy
# 或
cd src/autonomy/autosim && pip install -e ".[dev]"
```

---

## 2. Fake（最快验证）

```bash
cd /workspace/autonomy
BACKEND=fake \
  src/autonomy/autosim/scripts/run.py
```

另开终端遥控：

```bash
src/autonomy/autosim/scripts/teleop.py
# w/x 线速度，a/d 角速度，space/s 停车；需 TTY 焦点
```

---

## 3. Habitat

```bash
# 选择场景和机器人
SCENE=17DRP5sb8fy ROBOT=unitree_go2 \
  src/autonomy/autosim/scripts/run.py

# 空场景查看 Google Robot
SCENE=empty ROBOT=google_robot \
  src/autonomy/autosim/scripts/run.py

# 列出可用名称
(cd src/autonomy/autosim && python3 -m autosim --list)
```

`SCENE` 可写 `config/scenes/` 中的名称、场景 YAML、GLB/USD 路径或 `empty`；
`ROBOT` 可写 `config/robots/` 中的名称。传感器在平台 / 机器人 YAML 中配置。
也可以直接传 CLI 参数：

```bash
src/autonomy/autosim/scripts/run.py \
  --scene 17DRP5sb8fy --robot unitree_go2
