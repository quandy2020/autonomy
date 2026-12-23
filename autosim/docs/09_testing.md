# 09 · 测试

以 pytest 为主；Isaac 全链路需 Kit，单测用 mock / 纯 numpy。

| 相关 | 链接 |
|------|------|
| 架构 | [02](02_architecture.md) |
| 排错 | [10](10_troubleshooting.md) |

---

## 1. 单元测试

```bash
cd src/autonomy/autosim
python3 -m pytest tests -v
```

| 范围 | 示例 |
|------|------|
| 配置 / 通道 | `test_config.py` |
| Fake 联调 | `test_fake.py` · `test_runner_smoke.py`（需 automsgs） |
| MuJoCo | `test_mujoco.py`（需 `mujoco` 包） |
| 机械臂植物 | `test_articulation.py` 轨迹插值；`test_mujoco.py` 中 `test_arm` kinematic joints |
| Gazebo Sim | `test_gzsim.py`（需 `ign gazebo`） |
| Isaac 无 Kit | `test_backend.py`：传感器布局、floorplan、PhysX block_motion mock |
| Traffic / Policy | `test_isaac_traffic_policy.py`（Arena、激光融合、PolicyDriver 配置） |
| Habitat humanoids | `test_habitat_humanoids.py`（资产发现、gait、config；无需 Kit） |
| 视觉步态 | `test_gait.py` 相位 / 限位 / 让位；`test_gait_cmdvel.py` 经 Runner 的 `/cmd_vel` 闭环 |
| 光学坐标系 | `test_optical_frames.py`：图像帧 id、`tf_static` 光学边（需 automsgs） |
| 自检脚本 | `test_docs.py` · `test_config_matrix.py` · `test_asset_integrity.py` |
| 消息编码 | `test_messages.py` |

```bash
# 避开 ROS launch_testing 插件冲突时：
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3.12 -m pytest tests/test_isaac_traffic_policy.py -q
```

依赖：`automsgs` Python 绑定；仓库不再附带 `stubs/`。

---

## 2. 静态自检

```bash
cd src/autonomy/autosim
python3 scripts/check_docs.py             # 链接 / 围栏 / docs 索引
python3 scripts/check_config_matrix.py    # 档案 × 后端 preflight
python3 scripts/check_robot_assets.py     # URDF / mesh 与 source.json 哈希
python3 scripts/check_gait_physics.py     # 步态公式 + 实现周期双重复算
```

四者都是只读脚本，失败返回 1；矩阵里的 `skip` 指该档案没有 USD 机器人。用法与参数见 [16](16_usage.md)，推导见 [17](17_gait_derivation.md)。

---

## 3. Isaac 冒烟（需 Isaac Python）

```bash
ISAACLAB_PATH=/workspace/isaaclab \
  /workspace/isaaclab/isaaclab.sh -p \
  src/autonomy/autosim/scripts/smoke_isaac_camera.py
```

期望输出含 `CAMERA_OK`（RGB 非空且深度有限点足够）。

---

## 4. 手工验收清单

| 项 | 期望 |
|----|------|
| Fake sim + teleop | 机器人在 Autoviz 中移动 |
| Isaac RGB / depth | 图像稳定；深度为伪彩而非乱闪 |
| `/map` | 室内自由空间与墙体合理（`nav`） |
| `/overall/map` | Habitat：PLY `source` 楼层轮廓完整；Isaac：家具轮廓（USD 采样） |
| `/camera/chase/image_raw` | 身后跟随；机身朝向与运动一致、距离合适 |
| 穿墙 | `block_motion: true` 时位姿停在障碍外 |
| `mode: slam` | 无 GT OccupancyGrid `/map`、无 `map→odom`；`publish: true` 时仍可有 `/overall/map` |
| MuJoCo test_arm + automanip | Autoviz RobotModel 随 `move-named ready` 动（`enable_loopback: false`） |

---

## 5. 维护建议

- 新后端：至少 mock `set_pose` / `color_depth` 形状断言。
- 改发布契约：同步 [06](06_topics.md) 与 runner 单测。
- 大场景不进 CI；floorplan 单测用仓库内 `rooms.json`（若存在）或 skip。
