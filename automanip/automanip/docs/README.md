# Automanip 文档

机械臂规划 / 执行栈说明。实现与目录约定见 [../README.md](../README.md)；OCP 子库见 [../../bolza/docs/README.md](../../bolza/docs/README.md)。

| 文档 | 内容 |
|------|------|
| [mujoco_panda_demo.md](./mujoco_panda_demo.md) | AutoSim MuJoCo Franka Panda：柜桌往返抓取、腕部 RGB-D、YOLO、Autoviz |
| [archify/README.md](./archify/README.md) | 运行时 / 规划 / PlanAndExecute / Action 生命周期图 |

## 相关配置

| 路径 | 用途 |
|------|------|
| [`conf/manipulation.pb.txt`](../conf/manipulation.pb.txt) | 默认 loopback 开箱 |
| [`conf/manipulation_mujoco.pb.txt`](../conf/manipulation_mujoco.pb.txt) | MuJoCo 植物（无 loopback；完整字段，需匹配当前 proto） |
| [`test_data/panda.urdf`](../test_data/panda.urdf) / [`panda.srdf`](../test_data/panda.srdf) | 规划组 `arm`、夹爪 `gripper`、命名姿态 |
| [`../../../autosim/config/manip_mujoco.yaml`](../../../autosim/config/manip_mujoco.yaml) | AutoSim 植物 + 腕部相机 |
| [`../../../autosim/config/mujoco/panda.xml`](../../../autosim/config/mujoco/panda.xml) | 柜 / 桌 / 物体 mocap |
| [`../../../autoviz/config/manip.autoviz`](../../../autoviz/config/manip.autoviz) | 3D + Image 会话 |
