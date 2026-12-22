# 位置目标检查器

只判位置，不判朝向。它与 `SimpleGoalChecker` 的差别不在「判什么量」，而在两个入口各自怎么组合
这些量：路径长度门只在传入非空路径时才算，终止入口干脆传空路径跳过它。

## 判据

`IsGoalReached` 内部直接调 `IsGoalXYReached`，并传入一个**空路径**——因此路径长度检查被跳过，
朝向也完全不参与：

$$
\lVert p - p_g \rVert < r_{xy}
$$

`GetTolerances` 里朝向容差固定返回 0，注释写明「we don't check it」，可以反向印证这一点。

:::{note}
**名字里的 Position 是「只判位置」的意思。** 需要位置与朝向同时满足，用 `SimpleGoalChecker`
的终止入口或 `StoppedGoalChecker`；换成本实现反而会放开朝向。
:::

本类同样没有被 `ControllerServer` 构造，配置里写它的类名不会生效：`goal_checker.plugin` 只被读入、
不参与选类。要用得自己注册。

![圆内即成功：四种朝向都通过，只有距离参与判定](../images/fig_position_only.png)

左半说明判据的形状：半径 0.10 的圆内，四个朝向不同的车全部判成功，朝向完全不参与。右半把同一把
尺子铺在直线距离上，标出两个阈值——中间那一段只在删掉 `checker_options` 之后才会从「失败」变成
「成功」，这也是「改了配置行为突然变松」的来源。

## 数据流与接口

入口与 `SimpleGoalChecker` 相同，区别是终止入口传入空路径，朝向也不读：

| 函数 | 输入 | 判据 |
|---|---|---|
| `IsGoalReached` | 位姿 + 目标 | 只算平面距离 |
| `IsGoalXYReached` | 位姿 + 目标 + 路径 | 路径门 + 距离 |

| 输入 | 是否参与 | 说明 |
|---|---|---|
| 平面位置 | 是 | 唯一判据 |
| 朝向 | 否 | `GetTolerances` 的朝向容差恒为 0 |
| 速度 | 否 | 冲过目标也照样判成功 |
| 路径 | 仅 XY 入口 | 非空时才检查剩余长度 |

输出同样是一个布尔值；调用方不会因为「朝向不对」得到任何提示，这正是它和 Simple 终止入口的
差别。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `xy_goal_tolerance` | double，配置 0.10 / 代码兜底 0.25 | 唯一生效的判据 | 调小反复修正，调大提前判到 |
| `yaw_goal_tolerance` | double，字段存在但本实现不读 | 无 | 改它不影响结果，别在这里改朝向判定 |

## 与底盘几何的关系

既然不判朝向，位置容差就成了唯一旋钮。对阿克曼底盘，位置到了但车身还斜着，这个检查器
会直接判成功——需要姿态对齐的作业不能用它。

## 使用指南

本类没有接进 `ControllerServer`，配置里写 `plugin: PositionGoalChecker` 不会换实现。直接使用要在
自己的控制循环里构造并调用：

```cpp
autonomy::control::checker::PositionGoalChecker goal_checker;
goal_checker.SetXYGoalTolerance(0.10);
const bool done = goal_checker.IsGoalReached(pose, goal, velocity);
```

验证只判位置：给一个朝向差 90°、位置在 0.05 m 内的目标，调用应立即返回 `true`。返回 `false` 时
先查传入的位姿单位（米与弧度），不要先改容差。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 到点后仍在原地打转 | 另有环节在要求对齐朝向，本检查器不判它 | 查控制器与上层任务，或换用判朝向的检查器 |
| 停歪了也算到点 | 本检查器不判朝向，这是预期行为 | 需要姿态对齐时用 `SimpleGoalChecker` 的终止入口或 `StoppedGoalChecker` |
| 路径没走完就判到点 | 终止入口传的是空路径，路径门被跳过 | 需要路径门就用 XY 入口并传入完整剩余路径 |
| 末端抖动 | 控制器与检查器阈值冲突 | 两处容差统一 |

## 数值示例

车长 0.4 米、差速底盘，位置容差 0.04 米：

| 指标 | 值 | 说明 |
|---|---|---|
| 位置容差 | 0.04 米 | 车长的十分之一 |
| 典型达成时间 | 1 到 2 秒 | 从 0.5 米外对准 |

要姿态对齐的场景，把这一项换回 `SimpleGoalChecker`（终止入口含朝向）或
`StoppedGoalChecker`（含朝向且要求停稳）。

## 小结

位置目标检查器把「到点」定义为**只**满足位置。它比 `SimpleGoalChecker` 少一道路径门限、
少一项朝向判定，因此更容易停、也更容易停歪。

## 延伸阅读

- 只看距离：[简单目标检查器](01_simple_goal_checker.md)
- 要求停稳：[停止目标检查器](03_stopped_goal_checker.md)
- 检查器总览：[检查器](../02_checkers.md)
