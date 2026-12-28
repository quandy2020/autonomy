# 模块概览与配置

`autodriver` 是仓库里唯一持有设备句柄的模块。它读 `autodriver_hardware.yaml`，把相机、激光、雷达、
摇杆与底盘包装成 autolink 通道，算法层只看见消息，看不见厂商 SDK。

## 模块边界

| 归属 | 内容 |
|---|---|
| 属于 autodriver | 设备枚举、厂商 SDK 封装、时间戳与坐标系标定、底盘执行与安全门控 |
| 不属于 autodriver | 定位、规划、控制律、任务编排（分别在 `autonomy/` 下的域） |
| 与 autolink 的契约 | 只走通道与服务，不直接调用别的模块头文件 |

边界的一句话判据：**这段代码在没有真实设备时还能不能编译通过**。能，它就不该放在这里。

## 三个配置段

配置文件顶层的 3 个段各自独立开关，缺段即视为关闭：

| 段 | 管什么 | 典型键 |
|---|---|---|
| `chassis` | 底盘后端与运动学 | `enable`、`backend`、`locomotion`、`require_arm` |
| `joy` | 手柄直连与使能按键 | `enable`、`device`、`enable_button` |
| `sensors` | 相机、激光、雷达的多实例声明 | 每类设备一个条目，`params_file` 指向厂商参数 |

三段的加载顺序固定：先 `sensors` 建通道，再 `chassis` 建执行链，最后 `joy` 接管输入。顺序错了，
手柄会指向一个还没注册的底盘后端。

## 后端插拔

底盘后端走厂商 Registry：`backend` 是键，`stub` 是默认实现。换厂商只做两件事：

1. 在注册表里加一个键；
2. 写一个实现 `ChassisManager` 接口的类，把差速或阿克曼指令翻译成 SDK 调用。

`locomotion` 决定运动学分支，取值 `differential`、`omni`、`ackermann`、`legged`、`wheel_legged`、
`humanoid`。它同时约束控制层能用哪些控制器：给差速底盘配全向控制器，仿真能跑，实机会来回摆。

## 数据流

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  Y["autodriver_hardware.yaml"] --> L["配置加载"]
  L --> S["传感器采集"]
  L --> C["底盘后端"]
  S --> CH["autolink 通道"]
  C --> G{"安全门控"}
  G -->|通过| EX["SDK 执行"]
  G -->|拒绝| RJ["拒绝并上报"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  class Y,L,S,C process
  class CH data
  class G decision
  class EX data
  class RJ failure
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 参数

| 键 | 默认 | 取值 | 影响 |
|---|---|---|---|
| `chassis.enable` | `false` | 布尔 | 关闭时进程照常起，只是不建执行链 |
| `chassis.backend` | `stub` | Registry 键 | 决定加载哪个厂商实现 |
| `chassis.locomotion` | `differential` | 六种运动学 | 约束可用控制器集合 |
| `chassis.require_arm` | `false` | 布尔 | 机械臂未就绪时是否拒绝底盘指令 |
| `joy.enable` | `true` | 布尔 | 手柄接管开关 |
| `joy.enable_button` | `4` | 按键号 | 按住才允许手动速度 |

改完参数必须重启进程：配置在加载阶段一次性构建对象图，运行期不做热重载。

下一步：[构建、启动与排障](03_ops.md)。
