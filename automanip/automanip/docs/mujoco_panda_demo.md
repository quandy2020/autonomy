# MuJoCo Panda 柜桌抓取演示

固定基座 Franka Panda + 夹爪，在 AutoSim MuJoCo 里把物体在**柜子**（`+X`）和**桌子**（`−X`）之间往返搬运。规划走 `automanip.manipulation` 的 `/automanip/move`（Pilz PTP + KDL），执行走关节轨迹话题；腕部 RGB-D、YOLO 2D 检测和 Autoviz 叠在同一世界系 `panda_link0`。

入口脚本：[`autosim/scripts/run_manip_demo.py`](../../../autosim/scripts/run_manip_demo.py)。叠层与槽位：[`autosim/scripts/manip_demo_viz.py`](../../../autosim/scripts/manip_demo_viz.py)。

## 启动

在已 `source install/setup.bash`、且 `automanip.manipulation` / Autoviz 在 `PATH` 上的环境里：

```bash
export MUJOCO_GL=egl
export DISPLAY=:1          # 本机 X11，按实际修改
python3 -u src/autonomy/autosim/scripts/run_manip_demo.py
```

脚本会拉起：

1. AutoSim（`config/manip_mujoco.yaml`，MJCF `config/mujoco/panda.xml`）
2. `automanip.manipulation`（临时 conf：安装版 proto 能解析的字段子集）
3. Autoviz（`autoviz/config/manip.autoviz`）
4. YOLO `mainboard`（存在 `data/perception_onnx/models/yolo26n.onnx` 时）

停止：`python3 src/autonomy/autosim/scripts/stop.py`，不要在宿主机 `pkill -f run_manip_demo`（会误杀 `docker exec`）。

## 场景与坐标系

世界 / 规划基座 / Autoviz FixedFrame 均为 **`panda_link0`**。末端 `panda_hand_tcp`。腕部相机 `camera_link` 与夹爪 TCP 同原点，MJCF 额外 `euler="0 -1.5708 0"`，故 **X 朝前、Y 朝上、Z 朝右**（不是 REP-103 光轴：X 前、Y 左、Z 上）。深度反投影用 `p_link = (z, -oy, ox)`。

| 家具 | 位置（约） | 抓取接近 |
|------|------------|----------|
| 空心柜 | 中心 `x≈0.74` | 从开口沿 **−X** 进入，TCP `+Z ≈ +X` |
| 桌 | 中心 `x≈−0.64`，台面 `z≈0.44` | **自上而下**，TCP `+Z ≈ −Z` |

初始物体：`bottle` / `apple` / `cup` 在柜前排上层；`book` / `banana` / `vase` 在桌面。柜内后排下层是桌面物体的柜侧槽，前后排 **XY 不重叠**，往返时不会两件叠在同一格。

命名姿态（`panda.srdf` 与 `manip_demo_viz.POSES`）：

| 名 | 作用 |
|----|------|
| `ready` | 中位过境；Pilz PTP 关节插值必经，避免柜↔桌直线扫过柜板 |
| `clear` | 抬高、离开柜口；**柜内取出后**先到这里再去 `ready` |
| `look_cabinet` / `look_table` | 腕部 FoV 对准对应家具（每批一次） |
| `home` / `grasp` / `place` | SRDF 备用，演示主循环不用 |

每件物体另有柜 / 桌 `PREGRASP` 与 `GRASP` 关节解（开口侧接近，避开柜板 AABB）。

## 搬运流程

一批三个物体，循环 `桌 → 柜` 再 `柜 → 桌`：

```
look_src → ready
  → 对每个物体:
       OPEN → PREGRASP_src → GRASP_src → CLOSE → attach
       → PREGRASP_src（抽出）
       → [柜侧] clear
       → ready → PREGRASP_dest → GRASP_dest → OPEN → detach
       → PREGRASP_dest → ready
```

- 夹爪话题 `/gripper_controller/joint_trajectory`，闭合后再 `attach`，物体才随手走。
- 携带：物体在 TCP 系下刚体跟随，偏置钳在 **4 cm** 内。腕部翻到桌面朝下时，不会把 10 cm 接近偏置变成「插进桌面」。
- 抬起后经过 `clear` / `ready`，再 PTP 到对侧。Autoviz 只画**当前这一段** Path（到位后隐藏，无 flow 箭头）；到位或 skip 时清空，避免绿弧叠满画面。

家具 MJCF `contype=0`（视觉），不靠 MuJoCo 接触。规划侧碰撞检测为 **AABB**；安装版 `ManipulationAction.Goal` **没有** `collision_object`（字段 15），演示里 `add_box` 不会写入规划场景。避障靠开口 IK + `ready`/`clear` 过境，而不是场景盒。

安装二进制必须配 **install 的 libautomanip**。混用 build 树会 SIGSEGV，且镜像里没有 `libompl.so.16`。未知 proto 字段（如 `enable_loopback`、`pipelines`）会让整份 text proto 解析失败，因此演示写入精简临时 conf，而不是直接喂 `manipulation_mujoco.pb.txt`。

## 感知与 Autoviz

腕部 RGB-D：640×480，`hfov 49.4°` / `vfov 38°`，4 Hz，量程 0.08–1.6 m。点云与 FoV 线在 `panda_link0`。

3D 检测：YOLO 框 + 深度反投影；只保留柜桌六类（bottle/cup/apple/book/banana/vase），`score≥0.45`，世界系 `z≥0.32`（丢掉地板 airplane 等误检）。YOLO 漏检时，同时发布**落在相机锥内的场景物体**。3D View 用 `DetectionBoxes`（`MarkerArray`）按类上色：

| 类 | 色 |
|----|----|
| bottle | 绿 |
| cup | 青 |
| apple | 红 |
| book | 蓝 |
| banana | 黄 |
| vase | 紫 |

2D `Detections`（`RecognitionBoundingBoxArray`）`label` 为 1–6（ColorCategory20），不是 COCO id。单色 `DetectionPoses` 默认关闭，避免盖住分色 box。

| 通道 | 类型 | 显示名 |
|------|------|--------|
| `/camera/rgb/image_raw` | Image | 腕部 RGB |
| `/perception/onnx/detect/preview` | Image | YOLO 预览 |
| `/camera/depth/points` | PointCloud2 | WristDepthCloud（`use_fixed_frame`） |
| `/camera/depth/fov` | Marker | 视锥 |
| `/automanip/detections` | BoundingBoxArray | Detections |
| `/automanip/detection_markers` | MarkerArray | DetectionBoxes |
| `/automanip/scene_markers` | MarkerArray | 柜桌物体 |
| `/automanip/planned_path` / `executed_path` | Path | 臂轨迹 |
| `/automanip/gripper_pose` | PoseStamped | 夹爪 |
| `/autosim/object_pose` | TransformStamped | mocap `obj_*` |

Autoviz 软件 GL 可能打 `failed to create drawable`，窗口往往仍可用。

## 动作与植物

| 话题 | 方向 |
|------|------|
| `/automanip/move` | Action，关节目标 |
| `/arm_controller/joint_trajectory` | 臂执行 |
| `/gripper_controller/joint_trajectory` | 夹爪 |
| `/joint_states` | 植物反馈（规划组 7 轴；夹爪 2 轴一并发布） |
| `/tf` `/tf_static` | 链 |
| `/robot_description` | URDF |

`execution_deviation_tolerance` 在演示里为 **0**：植物 `joint_states` 含手指，与 7 轴规划轨迹维数不一致时，非零容差会误判 aborted。

## 相关文件

| 文件 | 说明 |
|------|------|
| [`test_data/panda.srdf`](../test_data/panda.srdf) | `arm` / `gripper`、`ready` `clear` `look_*` |
| [`conf/manipulation_mujoco.pb.txt`](../conf/manipulation_mujoco.pb.txt) | 完整 MuJoCo conf（需与当前 ManipulationOptions 一致） |
| [`autosim/config/manip_mujoco.yaml`](../../../autosim/config/manip_mujoco.yaml) | 植物与相机 |
| [`autoviz/config/manip.autoviz`](../../../autoviz/config/manip.autoviz) | 会话 |
| [archify](./archify/README.md) | 规划—执行运行时图 |
