# MuJoCo 抓取演示

固定基座 Franka Panda 加夹爪，在 autosim 的 MuJoCo 里把物体在柜子（`+X`）与桌子（`−X`）之间往返搬运。
规划走 `/automanip/move`（Pilz PTP + KDL），执行走关节轨迹话题，腕部 RGB-D 与检测结果叠在 `panda_link0`。

## 启动

```bash
export MUJOCO_GL=egl
export DISPLAY=:1
python3 -u src/autonomy/autosim/scripts/run_manip_demo.py
```

脚本依次拉起 autosim（`config/manip_mujoco.yaml`，MJCF `config/mujoco/panda.xml`）、
`automanip.manipulation`、autoviz，以及存在模型文件时的 YOLO 检测。

跑通的样子：autoviz 里出现柜、桌与 Panda，腕部画面叠出检测框，一轮搬运后物体从柜侧落到桌侧。

停止用 `python3 src/autonomy/autosim/scripts/stop.py`。不要在宿主机上 `pkill -f run_manip_demo`，
它会误杀容器里的 `docker exec`。

## 坐标系

世界、规划基座与 autoviz 的 FixedFrame 都是 `panda_link0`，末端是 `panda_hand_tcp`。腕部相机与 TCP
同原点，MJCF 里另加了绕 Y 轴 -90°，所以相机轴是 X 前、Y 上、Z 右，不是常见的 REP-103 光学系。
深度反投影按 `p_link = (z, -oy, ox)` 换算。

| 家具 | 位置 | 抓取接近方向 |
|---|---|---|
| 空心柜 | 中心 `x≈0.74` | 沿 `−X` 从开口进入 |
| 桌 | 中心 `x≈−0.64`，台面 `z≈0.44` | 自上而下 |

## 搬运流程

一批三个物体，先桌到柜，再柜到桌：

1. `look_src` 对焦，进 `ready`。
2. 开夹爪，走到源侧 `PREGRASP`，再到 `GRASP`，闭合后 `attach`。
3. 抽出到 `PREGRASP`，柜侧先过 `clear`，再进 `ready`。
4. 到目标侧 `PREGRASP`、`GRASP`，开爪 `detach`，回到 `ready`。

`ready` 是中位过境点，`clear` 用来离开柜口。柜内取出后必须先到 `clear`，否则直线扫过会带倒柜板。

| 姿态 | 作用 |
|---|---|
| `ready` | 中位过境，Pilz PTP 关节插值必经 |
| `clear` | 抬高离开柜口 |
| `look_cabinet` / `look_table` | 腕部视场对准对应家具 |
| `home` / `grasp` / `place` | SRDF 备用 |

## 三个容易踩的坑

- 安装版二进制必须配安装的 `libautomanip`。混用 build 树会段错误，镜像里也没有 `libompl.so.16`。
- 安装版 `ManipulationAction.Goal` 没有 `collision_object` 字段。演示里的 `add_box` 不会进规划场景，
  避障靠开口 IK 加上 `ready` / `clear` 过境。
- 未知 proto 字段会让整份 text proto 解析失败，所以演示写精简临时 conf，不直接加载完整配置。

## 感知与显示

腕部相机 640×480、4 Hz、量程 0.08–1.6 m。3D 检测用 YOLO 框加深深度反投影，只保留六个物体类，
`score≥0.45` 且世界系 `z≥0.32`，用来丢掉地板上的误检。

| 通道 | 类型 |
|---|---|
| `/automanip/detections` | BoundingBoxArray |
| `/automanip/detection_markers` | MarkerArray |
| `/automanip/planned_path` / `executed_path` | Path |
| `/autosim/object_pose` | TransformStamped |

`label` 是 1–6 的类别编号，不是 COCO id。单色 `DetectionPoses` 默认关闭，避免盖住分色框。

下一步：[Bolza 上手与配置](05_bolza_usage.md)。
