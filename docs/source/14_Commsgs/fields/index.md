# 字段参考

`automsgs` 的每个消息、每个字段在下面 14 页里都有一行：字段号、字段名、类型、标签、说明与定义位置。页面由 `docs/tools/gen_automsgs_fields.py` 从 `automsgs/proto` 生成，改定义后重跑脚本，`--check` 会在页面过期时报错。

说明列优先取 proto 注释；带 `†` 的行取自同构的 ROS 2 定义或本仓库消费方代码，来源登记在 `docs/tools/automsgs_field_notes.json`；`—` 表示两处都没有依据。

## 分页与覆盖

| 页 | 消息 | 字段 | proto 注释 | 补充说明 |
|---|---|---|---|---|
| [基础类型：时间、头、标识与动作状态](basic.md) | 36 | 57 | 33 | 24 |
| [几何、变换与轨迹](geometry.md) | 50 | 125 | 17 | 108 |
| [传感器数据](sensor.md) | 38 | 181 | 85 | 96 |
| [地图、定位与人形导航](map.md) | 32 | 142 | 17 | 125 |
| [感知结果与诊断](vision.md) | 28 | 81 | 15 | 66 |
| [控制与载具](control.md) | 29 | 144 | 28 | 116 |
| [可视化](visualization.md) | 34 | 157 | 58 | 99 |
| [机械臂](manipulation.md) | 53 | 261 | 11 | 250 |
| [分层地图与规划](strata.md) | 20 | 98 | 0 | 98 |
| [RPC：导航、跟随、遥操与任务](rpcs_navigation.md) | 53 | 164 | 37 | 127 |
| [RPC：系统、传感器与语音](rpcs_system.md) | 63 | 190 | 28 | 162 |
| [服务（srvs）](srvs.md) | 56 | 113 | 14 | 99 |
| [动作（actions）](actions.md) | 53 | 109 | 3 | 106 |
| [任务参数（task）](task.md) | 48 | 283 | 13 | 270 |
| **合计** | **593** | **2105** | **359** | **1746** |

## 读表方法

- `号` 是线上的字段号，改号等于改协议。
- `标签` 里的 `optional` 表示 proto3 显式存在性。
- `repeated` 表示列表，`oneof:x` 表示与同一 oneof 内其他字段互斥。
- `说明` 优先取自 proto 注释。
- 带 `†` 的行取自同构的 ROS 2 定义或本仓库消费方代码，来源登记在 `docs/tools/automsgs_field_notes.json`。
- 显示 `—` 表示两处都没有依据，此时语义以消费方代码为准，不要按字段名猜。
- 枚举表通常只有 `值` 与 `数值` 两列：proto 把语义写成成组横幅，横幅单独占一行并带数值区间；每个值都有自己的注释时，才多一列 `说明`。

## 怎么用

先定位消息，再看这一行的五列；各列含义见上一节。

| 手上的问题 | 从哪页开始 |
|---|---|
| 图像、点云、激光、IMU 的字段 | [传感器数据](sensor.md) |
| 位姿、速度、变换、多边形 | [几何、变换与轨迹](geometry.md) |
| 栅格地图、路径、里程计 | [地图、定位与人形导航](map.md) |
| 检测、分割、跟踪结果 | [感知结果与诊断](vision.md) |
| 对外 RPC 的请求与响应 | [RPC：导航、跟随、遥操与任务](rpcs_navigation.md)、[RPC：系统、传感器与语音](rpcs_system.md) |
| 服务与动作的消息壳 | [服务](srvs.md)、[动作](actions.md) |
| 任务配置与回充参数 | [任务参数](task.md) |

## 说明从哪里来

| 来源 | 标记 | 怎么核对 |
|---|---|---|
| proto 注释 | 无 | 直接看 `automsgs/proto` 对应行 |
| 同构的 ROS 2 定义 | `†` | 对照 ROS 2 同名消息；字段名与编号一致才可类比 |
| 本仓库消费方代码 | `†` | 看 notes 里登记的来源，或搜字段访问器 |
| 没有依据 | `—` | 不要猜；先读消费方代码，再补 notes 或 proto 注释 |

补说明的入口是 `docs/tools/automsgs_field_notes.json`：键为消息全名，值为字段到说明的映射，`_source` 记来源，`_summary` 是消息级摘要。改完重跑生成脚本，`†` 会跟着出现。

## 生成与校验

```bash
python3 docs/tools/gen_automsgs_fields.py          # 重新生成 14 页
python3 docs/tools/gen_automsgs_fields.py --check  # 页面过期时返回非零
```

改了 `.proto` 之后先跑生成，再跑文档门禁；`--check` 适合放进 CI，防止定义改了页面没跟上。


![每页字段数与说明来源](images/fig_fields_coverage.png)

横条是这一页的字段总数：蓝色来自 proto 注释，琥珀色来自 notes 登记。机械臂与任务参数几乎全靠notes——这两组是从 ROS 与 MoveIt 平移过来的定义，原 proto 没写注释；感官与可视化则以 proto 注释为主。

## 十四页

- [基础类型：时间、头、标识与动作状态](basic.md)
- [几何、变换与轨迹](geometry.md)
- [传感器数据](sensor.md)
- [地图、定位与人形导航](map.md)
- [感知结果与诊断](vision.md)
- [控制与载具](control.md)
- [可视化](visualization.md)
- [机械臂](manipulation.md)
- [分层地图与规划](strata.md)
- [RPC：导航、跟随、遥操与任务](rpcs_navigation.md)
- [RPC：系统、传感器与语音](rpcs_system.md)
- [服务（srvs）](srvs.md)
- [动作（actions）](actions.md)
- [任务参数（task）](task.md)

```{toctree}
:maxdepth: 1
:hidden:

basic
geometry
sensor
map
vision
control
visualization
manipulation
strata
rpcs_navigation
rpcs_system
srvs
actions
task
```

## 小结

字段参考把 338 个 proto 的 593 个消息、2105 个字段展开成表。它是定义的投影：读到与代码不符的地方，先跑 `--check` 确认页面是否过期，再改 `.proto` 或 notes。

## 延伸阅读

- 定义怎么生成：[Schema 与生成](../03_schema.md)
- 字段改动规则：[使用指南](../04_usage.md)
- 与 ROS 的对照：[消息定义综述](../09_survey.md)
