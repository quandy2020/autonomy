# Gazebo Sim 与 MuJoCo 后端

`mujoco` 与 `gzsim` 是两个外部引擎后端：都实现 `WorldBackend`，共用同一套 autolink 通道与
`autosim` 运行时。`mujoco` 依赖 Python 包 `mujoco>=3.1`；`gzsim` 依赖系统安装的 Gazebo Sim
（`ign gazebo` / Fortress）。它们与 `habitat`、`fake`、`isaac` 合计 5 个后端，全部在注册表里。

![MuJoCo 与 Gazebo Sim 两条外部引擎路线](images/fig_gzsim_mujoco_overview.png)

左栏是 MuJoCo 的 MJCF、mocap 与 Renderer 路线，右栏是 Gazebo Sim 的 SDF 与盒射线路线。底部四个方框是两者共用的接口：场景构建、后端、传感通道与 /cmd_vel。

## 问题与适用场景

| 你手上的资产或需求 | 选择 | 理由 |
|---|---|---|
| 已有 MJCF 模型（`.xml`） | `mujoco` | 直接加载 MJCF，激光走 `mj_ray` |
| 需要 URDF 关节臂与离屏 RGB-D | `mujoco` | URDF 关节运动学与 `mujoco.Renderer` |
| 已有 Gazebo SDF 或 world 文件 | `gzsim` | 无头 `ign gazebo` server 直接加载 |
| 只需跑通道回归 | `fake` | 不需要任何外部引擎 |
| 需要照片级室内场景 | `habitat` | HM3D / MP3D / GLB 渲染 |
| 需要 PhysX 接触与 USD 资产 | `isaac` | Kit + PhysX 刚体物理 |

两个后端都支持用 `scenario` 程序化生成场景：默认把 `habitat.scenario` 的占据栅格编译成墙盒，
不用额外准备模型文件就能跑通闭环。

## 对照

| 项 | `mujoco` | `gzsim` |
|---|---|---|
| 依赖 | `pip install -e "autosim[mujoco]"` | 系统安装 Gazebo Sim Fortress（`ign gazebo`） |
| 场景文件 | MJCF `.xml`；或 `scenario` 墙盒 | SDF `.sdf` / `.world`；或 `scenario` 墙盒 |
| 步进 | `mj_step`，mocap body 写入位姿 | 无头 `ign gazebo -s -r`，`set_pose` 写位姿 |
| 激光 | `mj_ray` | 对 SDF 墙盒做平面 / 针孔射线 |
| RGB-D | `mujoco.Renderer`（EGL），失败回退 `mj_ray` | 对同一套墙盒做针孔射线 |
| 关节 | URDF 关节运动学，发布 `/joint_states` | 只驱动 kinematic 底盘，关节入口关闭 |

两个后端的共同点：

- 把 `habitat.path` 指向场景文件时直接加载该场景；否则按 `scenario` 栅格合并成墙盒，
  再用墙盒重新栅格化 `/map`。
- 轮式底盘不走物理引擎的驱动：Runner 用差速植物积分位姿，再写进 MuJoCo 的 mocap body
  或 Gazebo 的 `robot` 模型。
- 出生位姿若落在占据格，会挪到最近空闲格（`ensure_lidar_spawn`），避免射线从墙体内发出。
- 能力位相同：关闭 `surround`、`panorama`、`navmesh_map_sample`，打开
  `fallback_camera_tf`，关闭 `serialize_sensors`。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["scenario 栅格或场景文件"] --> B["墙盒 / MJCF / SDF"]
  B --> C["mujoco / gzsim 后端"]
  C --> D["/scan /points /camera /odom /tf /clock /map"]
  E["/cmd_vel"] --> C

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B process
  class A,D,E data
  class C external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

传感输出与其他后端同名：二维激光 `/scan`、三维点云 `/points`、相机 `/camera/…`、IMU、里程计、
TF 与时钟；动态障碍与行人由 Runner 的 Traffic 推进，两个后端在射线查询中合并动态命中。
内部实现位置：

| 目录 | 内容 |
|---|---|
| `autosim/backends/mujoco/{world,scene,go2}.py` | MJCF 场景构建、mocap 位姿、`mj_ray` 与 Renderer |
| `autosim/backends/gzsim/{world,scene}.py` | SDF 场景构建、无头 server、盒射线传感 |
| `autosim/config/mujoco/*.xml` | `room.xml`、`stairs.xml`、`panda.xml`、`test_arm.xml` |
| `autosim/config/gzsim/room.sdf` | Gazebo 示例世界 |

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `mujoco.timestep` | float，0.002 s | MuJoCo 物理子步长 | 过大时 `mj_step` 不稳，过小则步进变慢 |
| `gzsim.timestep` | float，0.004 s | Gazebo server 步长 | 过大时接触与运动失真 |
| `mujoco.block_motion` / `gzsim.block_motion` | bool，false | 是否拦截越界位移 | 默认不拦，机器人可能穿墙 |
| `habitat.path` | str，空 | 指向 `.xml` 或 `.sdf` / `.world` | 路径错时找不到场景 |
| `scenario.enabled` | bool，true | 没有场景文件时用栅格生成墙盒 | 关闭且没有 `path` 时没有几何 |
| `sensors.camera.depth_points_stride` | int，4 | 深度点云降采样步长 | 设为 1 时 CPU 射线变慢（640×480 约 3 秒一帧） |

MuJoCo 的夹具与机器人链路另有 `config/manip_mujoco.yaml`、`config/test_arm_mujoco.yaml` 与
`config/dreamwaq_mujoco.yaml` 三份示例配置。

## 使用指南

先确认依赖与配置，再启动。MuJoCo 需要先装 extra；Gazebo Sim 需要 `ign` 或 `gz` 在 PATH 里：

```bash
pip install -e "autosim[mujoco]"
python3 src/autonomy/autosim/scripts/run.py -b mujoco -m nav --check-config
python3 src/autonomy/autosim/scripts/run.py -b mujoco -m nav
python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav
```

怎么确认做对了：`--check-config` 返回 0；启动后 `/clock` 持续推进，`/scan` 有非零距离；
下发速度后 `/odom` 位姿连续变化。场景不对时先用 `-s empty` 跑通，再换回 `scenario` 或场景文件。

## 与 ROS 2 的边界

`gzsim` 后端只启动无头 Gazebo server，不加载 ROS 2 插件，也不把 Gazebo topic 转成 autolink。
需要对接已有 Gazebo 插件或 ROS 节点时，仍要另写转换层。三个转换点必须先对齐：

| 项 | Gazebo 侧 | 本栈侧 | 处理 |
|---|---|---|---|
| 时间戳 | 秒加纳秒 | 纳秒整数 | 合并，避免精度丢失 |
| 坐标系 | 世界与模型帧 | 地图与基座帧 | 显式映射 |
| 消息 | ROS 消息 | protobuf | 逐字段转换 |

时间戳最容易出错：秒与纳秒分开的结构在转换时若只保留秒，高频数据会出现重复时间戳。
内置 `gzsim` 后端省掉了这层转换，但只支持 SDF 世界与盒射线传感，不提供 Gazebo 的 GPU 传感器。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| `mujoco` 启动报缺包 | 没装 MuJoCo extra | 执行 `pip install -e "autosim[mujoco]"` |
| `gzsim` 报找不到 `ign` | 没装 Gazebo Sim 或不在 PATH | 安装 ignition-fortress，核对 `which ign` |
| 机器人穿墙 | `block_motion` 默认为 false | 打开对应后端的 `block_motion` |
| 画面更新很慢 | EGL 不可用回退到 `mj_ray`，或 stride 为 1 | 检查 `MUJOCO_GL=egl`，按需调大 stride |
| 关节指令无反应 | `gzsim` 只驱动底盘 | 换 `habitat` 或 `mujoco` |
| 模型不在预期位置 | 场景文件原点或 spawn 不一致 | 用 `--print-config` 核对 spawn |
| 点云堆在原点 | `sensor_frames` 与 URDF 不一致 | 核对传感器帧名与模型 |

## 小结

`mujoco` 与 `gzsim` 把外部场景文件接进了同一套 `WorldBackend` 协议：MuJoCo 负责 MJCF、
关节运动学与离屏 RGB-D；Gazebo Sim 负责 SDF 世界与盒射线传感。两者都不依赖 Gazebo 的 GPU
传感器或 ROS 2 插件，默认不拦截越界位移；关节控制仍要回到 `habitat` 或 `mujoco`。

## 延伸阅读

- 后端能力对照：[仿真综述](09_survey.md)
- 配置与命令行：[使用指南](04_usage.md)
- 后端注册与能力位：[仿真架构](05_architecture.md)
- 机器人关节与后端边界：[车辆抽象与舞台](08_vehicle_stage.md)

接下来读：[车辆抽象与舞台](08_vehicle_stage.md)。
