# 简单目标检查器

这个名字容易误会：`SimpleGoalChecker` 有两套判据，一套只看位置，一套位置加朝向，由调用
方决定用哪个。速度两套都不看。

## 判据

两个入口，条件不同：

| 入口 | 判据 | 用在哪 |
|---|---|---|
| `IsGoalXYReached(pose, goal, vel, path)` | 先看剩余路径长度是否超过 `path_length_tolerance`；再比位置；`stateful` 时记住已满足 | 路径中段的「是否已到终点附近」 |
| `IsGoalReached(pose, goal, vel)` | 位置且朝向都在容差内 | 终止判定，不复用中段的记忆 |

$$
\lVert p_{\text{robot}} - p_{\text{goal}} \rVert_2 < r_{xy}
\quad\wedge\quad
|\Delta\psi| \le r_{\psi}
$$

朝向那一半只在终止入口生效。把 `yaw_goal_tolerance` 调得很小，症状就是「位置到了却一直
不停」：中段早就满足了，终止判定还卡在角度上。

路径长度这一项只在调用方给了非空路径时才检查；空路径不会被当成「剩余 0 米」，否则车会
提前锁死终点。

![两个入口的判据差异](../images/fig_simple_goal_entries.png)

左边两栏把两个入口逐条件对齐：中段查路径长度、只比位置；终止查位置加朝向、不管路径。
右边四行是四种典型症状各自落到哪一行判据上。

## 数据流与接口

检查器不订阅通道，也不发布消息：它由 `ControllerServer` 在每拍直接调用，输入是位姿、目标、速度
与剩余路径，输出只有一个布尔值。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["/odom 或定位输出"] --> B["ControllerServer 第 2 步取位姿"]
  B --> C["第 3 步取实测速度"]
  C --> D["检查器输入：位姿、目标、速度、路径"]
  D -->|true| E["结束本段"]
  D -->|false| F["继续本拍控制"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class C,E,F process
  class A,B,D data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 备注 |
|---|---|---|
| `query_pose` | 当前位姿 | map 系；缺失时根本到不了检查器 |
| `goal_pose` | 目标位姿 | 来自任务层或行为树 |
| `velocity` | 实测速度 | 原生通道取不到时控制器先报错 |
| `path` | 剩余全局路径 | 只在 XY 入口参与路径长度门 |

| 输出 | 含义 | 调用方的动作 |
|---|---|---|
| `true` | 本段目标已满足 | 停止发速度、上报成功 |
| `false` | 尚未满足 | 继续控制，直到超时或任务取消 |

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `xy_goal_tolerance` | double，配置 0.10 / 代码兜底 0.25 | 到达半径 | 调大更容易成功、终点偏移大；调小更精确、易反复微调 |
| `yaw_goal_tolerance` | double，配置 0.20 / 代码兜底 0.20 | 终止入口的朝向容差 | 调大允许斜着停；调小到小于底盘角分辨率则永不停 |
| `path_length_tolerance` | double，配置 0.35 / 代码兜底 0.35 | 中段入口的剩余路径长度上限 | 调大更早判到点；调小到小于规划器 `tolerance` 则永不满足 |
| `stateful` | bool，配置 true | 记住「位置已满足过」 | 关掉后被推离会重新判未到达 |
| `xy_goal_tolerance_buffer` | double，0.0（代码成员，无配置项） | stateful 复位的额外余量 | 仓库内没有路径把它设成非零，等于恒不复位 |

## 适用

| 场景 | 是否适用 | 原因 |
|---|---|---|
| 巡检点停留 | 适用 | 朝向不重要 |
| 货物对接 | 不适用 | 需要姿态对齐 |
| 高速通过点 | 不适用 | 可能冲过 |
| 调试与联调 | 适用 | 行为最易预测 |

## 使用指南

仓库里实际生效的只有 `SimpleGoalChecker`，它由 `ControllerServer` 固定构造，参数来自
`controller.pb.txt` 的 `checker_options`：

```text
checker_options {
  goal_checker { xy_goal_tolerance: 0.1  yaw_goal_tolerance: 0.2  stateful: true }
}
```

改完重启控制进程，再用两条命令确认行为：

```bash
autolink channel hz /cmd_vel        # 到点后应停止发布或发布零速
autolink channel echo /odom        # 末段位姿应稳定在目标容差内
```

`/cmd_vel` 归零但任务不结束，说明终止判据没通过——先看朝向，再看速度（如果挂了停止检查器）。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 位置到了却不停 | 终态还要求朝向，`yaw_goal_tolerance` 太紧 | 放宽到 0.1–0.2 rad，或改用只判位置的路径 |
| 反复微调不停 | 容差小于控制精度 | 增大容差 |
| 高速冲过 | 不看速度 | 换停止目标检查器，或在控制器侧限速 |
| 提前判到点 | 调用方传了空路径，路径长度门限失效 | 传入完整剩余路径 |

## 与容差的配合

容差不是越小越好，它与控制精度、底盘分辨率共同决定能否稳定满足：

| 容差相对控制精度 | 结果 |
|---|---|
| 明显大于 | 稳定通过，终点略偏 |
| 接近 | 偶发满足，表现为时好时坏 |
| 明显小于 | 永不满足，任务超时 |

第二种最危险：它不会立刻失败，而是在不同场地得到不同结论，让问题难以复现。设定容差时
应至少为控制精度的两倍。

判定通过之后，任务层还应确认车辆确实停在该点，否则宽松容差会让后续作业在错误位置
开始。工程上常见的做法是把容差写成配置而不是常量，便于按任务类型区分：巡检点可以宽，
对接点必须严。

## 小结

简单目标检查器回答「够不够近」，终止时再加一条「朝向对不对」。它是最常被接线的判据，也
是最容易被名字误导的一个。

## 延伸阅读

- 只需位置：[位置目标检查器](02_position_goal_checker.md)
- 需要停稳：[停止目标检查器](03_stopped_goal_checker.md)
- 检查器总览：[检查器](../02_checkers.md)
