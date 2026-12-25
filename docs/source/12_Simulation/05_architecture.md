# 仿真架构

仿真由「后端、桥接、运行时」三层组成：后端负责世界，桥接负责通道，运行时负责循环与
生命周期。

## 三层

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  BE["后端：habitat / fake / isaac / mujoco / gzsim（各自注册）"] --> BR["桥接：通道与消息转换"]
  BR --> RT["运行时：推进循环、看门狗、状态"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class BR,RT data
  class BE external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

后端之间不可见彼此的差异，桥接把它们统一成同一套通道，运行时决定节奏。

![一个协议、五个后端、五个能力开关](images/fig_autosim_backends.png)

左半是 `WorldBackend` 协议，右上是五个后端与各自的能力位，右下是五个能力开关的缺省值。
能力位取自 `autosim/backends/capabilities.py`，后端只声明能力，Runner 不按后端名字分支。

## 后端注册

| 机制 | 内容 | 位置 |
|---|---|---|
| 注册表 | 名字到工厂函数的映射，后端包在导入时自我注册 | `backends/registry.py` |
| 能力声明 | 五个布尔开关，默认值随后端不同 | `backends/capabilities.py` |
| 协议 | `WorldBackend`，引擎无关的感知与位姿生命周期 | `backends/protocol.py` |

`ensure_builtins()` 依次导入 `fake`、`habitat`、`isaac`、`mujoco`、`gzsim` 五个包，每个包在
导入时调用 `register()`。`backends/` 下还有一个未注册的 `holoocean ` 目录（目录名带尾随
空格），它不在注册表里。

能力声明的意义是让 Runner 不按后端名分支。例如 `serialize_sensors` 为真时，每拍只采一个
重传感器：Habitat 的 GL 采样是串行的，不这样做会拖慢整拍；Isaac 的 `/scan` 走 CPU 投射，
这条开关关掉后 RGB 才不会被激光饿着。

| 能力 | habitat | isaac | fake | mujoco | gzsim |
|---|---|---|---|---|---|
| `surround` 环绕相机 | 开 | 开 | 关 | 关 | 关 |
| `panorama` 全景 | 开 | 开 | 关 | 关 | 关 |
| `navmesh_map_sample` 导航网格取图 | 开 | 开 | 关 | 关 | 关 |
| `fallback_camera_tf` 相机 TF 兜底 | 关 | 关 | 开 | 开 | 开 |
| `serialize_sensors` 每拍只采一个重传感器 | 开 | 关 | 关 | 关 | 关 |

## 桥接

方向上只有两条：传感器写通道，`/cmd_vel` 读通道。配置里每个通道可以单独开关与改名，
下表是 `config/habitat.yaml` 的缺省值，其余预设沿用同一组键。

| 键 | 通道 | 方向 | 缺省 |
|---|---|---|---|
| `cmd_vel` | `/cmd_vel` | 读 | 开，类型 `twist_stamped` |
| `lidar_2d` | `/scan` | 写 | 开，15 Hz、360 束、±π、0.1–30 米 |
| `lidar_3d` | `/points` | 写 | 关，需要 URDF 有 `laser_link` |
| `tf` | `/tf`、`/tf_static` | 写 | 开，`publish_map_odom` 由 mode 决定 |
| `clock` | `/clock` | 写 | 开 |
| `truth` | `/gt/pose` | 写 | 关 |

三个细节决定能不能动起来：

| 项 | 取值 | 调错的后果 |
|---|---|---|
| `cmd_vel_type` | `twist_stamped` | 写成裸 `Twist` 时，读到的是另一套字节布局，解出 NaN，机器人一格都不动 |
| `watchdog_sec` | 0.5 秒 | 大于该值没收到指令就停；调太大会在失联后继续滑行 |
| `control_hz` | 50 | 与仿真推进绑定；和控制器 20 Hz 不同不冲突，但会改变指令生效的颗粒度 |

Habitat 没有物理引擎，所以配了 `block_motion: true`：越出导航网格或地图的指令直接拒绝，
代价是贴墙动作可能被整条丢弃，而不是擦着墙过去。`mujoco` 与 `gzsim` 的预设默认
`block_motion: false`，需要拦截越界位移时分别打开 `mujoco.block_motion` 与
`gzsim.block_motion`。

## 运行时

| 职责 | 说明 |
|---|---|
| 推进 | 按控制频率步进 |
| 看门狗 | 检测指令超时 |
| 生命周期 | 启动、暂停、退出 |

看门狗的存在是为了模拟真实的安全行为：指令中断时机器人应停车，而不是保持最后指令。

## 机器人抽象

| 层 | 内容 |
|---|---|
| 描述 | 底盘尺寸、传感器挂载 |
| 控制 | 速度到关节或轮速 |
| 传感器 | 相机、激光、IMU 参数 |

三者与真机共用描述文件，这是「同一份配置跑仿真与真机」的实现方式。机器人档案与后端
支持矩阵见[车辆抽象与舞台](08_vehicle_stage.md)。

## 数据流：循环顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["读指令"] --> B["推进物理"]
  B --> C["渲染与采样"]
  C --> D["发布通道"]
  D --> E["等待下一步"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A,B,C,E process
  class D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

四步顺序固定。把「发布」放在「推进」之前会让上层拿到上一帧数据，表现为控制滞后一拍。

## 小结

仿真架构是「后端、桥接、运行时」三层，后端用注册表与能力声明管理，桥接统一通道，运行时
控制节奏与安全。五个后端只在引擎与能力位上有差异，上层只认通道。

## 延伸阅读

- autosim 实现：[autosim](06_autosim.md)
- 外部引擎后端：[Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md)
- 车辆模型：[车辆抽象与舞台](08_vehicle_stage.md)
- 后端能力对照：[仿真综述](09_survey.md)
