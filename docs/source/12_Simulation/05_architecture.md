# 仿真架构

仿真由「后端、桥接、运行时」三层组成：后端负责世界，桥接负责通道，运行时负责循环与
生命周期。

## 三层

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
flowchart TD
  BE["后端：habitat / isaac / fake（三者自我注册）"] --> BR["桥接：通道与消息转换"]
  BR --> RT["运行时：推进循环、看门狗、状态"]
```

后端之间不可见彼此的差异，桥接把它们统一成同一套通道，运行时决定节奏。

![一个协议、三个后端、五个能力开关](images/fig_autosim_backends.png)

`backends/` 下还有 `gzsim` 与 `holoocean` 两个目录，但都不调用 `register()`：前者只有一个空
README，后者目录名带尾随空格、同样只有一个 README。它们查不到注册表，写进配置会直接报
未知后端。

## 后端注册

| 机制 | 内容 | 位置 |
|---|---|---|
| 注册表 | 名字到工厂函数的映射，后端包在导入时自我注册 | `backends/registry.py` |
| 能力声明 | 五个布尔开关，默认值随后端不同 | `backends/capabilities.py` |
| 协议 | `WorldBackend`，引擎无关的感知与位姿生命周期 | `backends/protocol.py` |

能力声明的作用是让 Runner 不按后端名分支。例如 `serialize_sensors` 为真时，每拍只采一个
重传感器：Habitat 的 GL 采样是串行的，不这样做会拖慢整拍；Isaac 的 `/scan` 走 CPU 投射，
这条开关关掉后 RGB 才不会被激光饿着。

## 桥接

方向上只有两条：传感器写通道，`/cmd_vel` 读通道。配置里每个通道可以单独开关与改名，
下表是 `config/habitat.yaml` 的缺省值。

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
代价是贴墙动作可能被整条丢弃，而不是擦着墙过去。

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

三者与真机共用描述文件，这是「同一份配置跑仿真与真机」的实现方式。

## 数据流：循环顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
flowchart TD
  A["读指令"] --> B["推进物理"]
  B --> C["渲染与采样"]
  C --> D["发布通道"]
  D --> E["等待下一步"]
```

四步顺序固定。把「发布」放在「推进」之前会让上层拿到上一帧数据，表现为控制滞后一拍。

## 小结

仿真架构是「后端、桥接、运行时」三层，后端用注册表与能力声明管理，桥接统一通道，运行时
控制节奏与安全。

## 延伸阅读

- autosim 实现：[autosim](06_autosim.md)
- Gazebo 对接： [Gazebo 与 ROS](07_gazebo_ros.md)
- 车辆模型： [车辆抽象](08_vehicle_stage.md)
