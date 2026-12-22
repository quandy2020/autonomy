# 简单进度检查器

判断车辆是否还在推进。它不是「单拍位移」判据，而是时间窗判据：记住一个基准位姿，只要
期间移动够远**或**转过够多，就把基准重置；否则超过允许时长即判卡住。

## 数学原理

记基准位姿 $b=(x_b,y_b,\theta_b)$、当前位姿 $p=(x,y,\theta)$、$r$ 为 `required_movement_radius`、
$\varphi$ 为 `yaw_progress_rad_`（0.35 rad）、$T$ 为 `movement_time_allowance`、$t_b$ 为建立基准的时刻。

重置条件是两个判据的析取：

$$
\text{reset}\iff \underbrace{\lVert p_{xy}-b_{xy}\rVert_2 > r}_{\text{走够了}}
\ \vee\ \underbrace{\bigl|\operatorname{wrap}(\theta-\theta_b)\bigr| \ge \varphi}_{\text{转够了}}
$$

不重置时，用从基准起算的历时判卡住：

$$
\text{stuck}\iff \text{now}-t_b > T
$$

`wrap` 把角差折回 $(-\pi,\pi]$，代码里是两次加减 $2\pi$：

$$
\operatorname{wrap}(\delta)=\delta-2\pi\left\lfloor\frac{\delta+\pi}{2\pi}\right\rfloor
$$

没有这一步，$179^\circ$ 与 $-179^\circ$ 之差会被算成 $358^\circ$，一次跨界的掉头就被当成「转够了」。

两个判据一处用严格大于、一处用大于等于：位移是 $>r$，航向是 $\ge\varphi$。差一个符号在贴边
状态（正好转满 0.35 rad）上会给出不同结论，写测试时按这条对齐。

以模块独立的 `controller.pb.txt` 为例（$r=0.10$ m、$T=20$ s、$\varphi=0.35$ rad）：

| 运动 | 单拍（20 Hz）增量 | 触发重置所需时间 |
|---|---|---|
| 0.5 m/s 直行 | 0.025 m | 0.2 s |
| 0.05 m/s 直行 | 0.0025 m | 2 s |
| 原地 0.5 rad/s 转 | 0.025 rad | 0.7 s |
| 原地 0.01 rad/s 转 | 0.0005 rad | 35 s；20 s 窗口不够，整机 300 s 才够 |

最后一行是这张表的用处：慢了 50 倍的转速，20 秒只攒到 0.2 rad，不够 0.35 rad，于是被报卡住。
换成整机的 300 秒窗口，同样转速能攒到 3 rad，判据就满足了——阈值要连同窗口一起看。

## 判据

每到一拍：

1. 与基准位姿的平面距离 > `required_movement_radius` → 重置基准，判有进度。
2. 否则，与基准的航向差 ≥ `yaw_progress_rad_`（缺省 0.35 rad）→ 也重置基准，判有进度。
3. 两者都不满足，就从基准时刻起算经过的时间，超过 `movement_time_allowance` 即判无进度。

第 2 条容易漏：原地转向也算进度。所以「原地打转会被误判卡住」这个担心，在本实现里不成立——
除非转速低到 `movement_time_allowance` 内转不够 0.35 rad。

![位移与航向两个重置触发，加一个超时窗口；图示按模块预设的 20 秒画](../images/fig_simple_progress.png)

左边那条锯齿就是「攒够 0.10 m 就归零」：0.02 m/s 爬行时每 5 秒归零一次，正常行驶看不出这个
过程，因为 0.5 m/s 时每 0.2 秒就归零。25 秒停车后线变平，再过 20 秒到 45 秒才判卡住——图中那段平线和它上面的括号就是这 20 秒的预算。
整机预设把这个窗口放大到 300 秒，同样的平线会拖到 325 秒。右边四行是每一拍的判断顺序，注意第一行只发生在
启动时刻，之后每拍都在后三行里选一条。

## 数据流与接口

检查器不订阅通道，它被 `ControllerServer` 在控制循环里同步调用：

| 项 | 内容 |
|---|---|
| 入口 | `Check(automsgs::msgs::geometry_msgs::PoseStamped&)` |
| 输入 | 当前位姿；只读 `position.x/y` 与 `yaw`，不读协方差 |
| 内部状态 | `baseline_pose_`、`baseline_time_`、`baseline_pose_set_` |
| 输出 | `bool`：true 表示有进度，false 表示判卡住 |
| 副作用 | 满足条件时用当前位姿重置基准，并用 `steady_clock` 重记时刻 |
| 复位 | `Reset()` 只清 `baseline_pose_set_`，下一拍重建基准 |

时间基准用的是 `steady_clock`，不受系统对时影响；把 `now` 换成系统时间会让 NTP 跳变直接变成
一次「卡住」或「一直有进度」。

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `required_movement_radius` | double，0.10（整机与模块）/ 0.15（探索）/ 0.5（代码兜底） | 算作「移动过」的最小位移，米 | 过大把慢速正常行进判成卡住 |
| `movement_time_allowance` | double，300（整机）/ 20（模块）/ 30（探索）/ 10.0（代码兜底） | 允许原地不动的时长，秒 | 过短在窄道对位时频繁误报 |
| `yaw_progress_rad_` | double，0.35（硬编码，无配置项） | 算作「转过了」的航向差，弧度 | 改配置无效；低于 0.0175 rad/s 时 20 s 攒不够 |

前两项在代码里是「配置大于 0 才覆盖」，删掉配置块会回落到 0.5 米与 10 秒。三份预设也不同：
`autonomy.pb.txt` 是 0.10 / 300，`controller.pb.txt` 是 0.10 / 20，`exploration.pb.txt` 是 0.15 / 30。

## 使用指南

调这两个量的顺序是「先算再调」，不要凭经验填：

| 步 | 做什么 | 判据 |
|---|---|---|
| 1 | 取最低巡航速度 $v_{\min}$ 与控制频率 $f$ | 从底盘配置与控制器频率读 |
| 2 | 算窗口内的位移预算 $v_{\min}T$ | 它必须明显大于 `required_movement_radius` |
| 3 | 把半径设成预算的 1/3 左右 | 留出 3 倍的抖动余量 |
| 4 | 用一次真实「顶住不动」验证 | 应在 $T$ 秒后报卡住 |
| 5 | 用一次最慢的正常通过验证 | 全程不应报卡住 |

代入模块预设：$v_{\min}=0.02$ m/s、$T=20$ s 时预算 0.4 m，半径 0.10 m 只占四分之一，爬行不会误报。
若把 $T$ 改到 3 秒，预算只剩 0.06 m，小于 0.10 m 的半径——正常爬行会被判卡住。

## 最小代码示例

检查器不订阅通道，构造后由控制循环每拍调用：

```cpp
#include "autonomy/control/checker/simple_progress_checker.hpp"

int main() {
  autonomy::control::checker::SimpleProgressChecker progress;
  progress.Initialize("progress_checker");      // 先落默认值：0.5 m / 10 s
  progress.SetRequiredMovementRadius(0.10);     // 覆盖模块预设
  progress.SetMovementTimeAllowance(20.0);      // 0 或负数被忽略
  progress.Reset();                             // 清基准，下一拍重建

  automsgs::msgs::geometry_msgs::PoseStamped pose;
  // 每拍填入当前位姿 (x, y, yaw) 后执行：
  if (!progress.Check(pose)) {
    // 窗口内既没走够、也没转够：判卡住，交给上层中止或恢复
  }
  return 0;
}
```

三个 setter 都只在参数大于 0 时生效。`Check` 内部会改基准位姿与时刻，并发调用同一实例会互相覆盖，按「一个控制器一个实例」使用。

## 误判来源

| 情况 | 现象 | 处理 |
|---|---|---|
| 缓慢对位 | 位移与转角都攒不够 | 调低 `required_movement_radius`，或延长 `movement_time_allowance` |
| 原地慢转 | 转角在时限内不到 0.35 rad | 提高转速；0.35 写死，换类也改不了它 |
| 起步瞬间 | 第一个基准还没建立 | 首拍自动建基准，无需额外条件 |

第二行是真正的边界：判断是否为「原地转」靠的是 0.35 rad 这个硬编码值，不是配置项。转得
比它慢，就会被当成没动。

## 与其他检查器配合

| 组合 | 效果 |
|---|---|
| 简单目标 + 简单进度 | 控制器默认接线就是这一对 |
| 位置目标 + 位姿进度 | 需要放开朝向或换角判据时用，但要自己接线 |
| 停止目标 + 简单进度 | 要求停稳后再判成功，同样需要自己接线 |

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 正常行驶被报卡住 | `required_movement_radius` 相对速度太大 | 降到 0.05 米量级 |
| 真卡住不报 | 时限太长，或删了配置用了 10 秒兜底 | 确认配置块存在且值合理 |
| 停车对位中频繁告警 | 时限 20 秒也扛不住原地微调 | 改用整机 300 秒的预设，或该任务期间暂停检查 |

## 数值示例

20 Hz 控制、0.5 米每秒行进，三份预设对照：

| 预设 | 半径 | 时限 | 0.02 m/s 爬行 30 s 的位移 | 结论 |
|---|---|---|---|---|
| 模块 `controller.pb.txt` | 0.10 m | 20 s | 0.40 m | 不误报 |
| 整机 `autonomy.pb.txt` | 0.10 m | 300 s | 0.40 m | 不误报，卡住报得更晚 |
| 探索 `exploration.pb.txt` | 0.15 m | 30 s | 0.40 m | 不误报 |

0.10 米对应约 0.2 秒的正常行驶，正常行进绝不会触发；触发点由「半径 + 时限」共同决定。
把时限拖到 300 秒，代价是真卡住也要 5 分钟才报。

## 小结

简单进度检查器用「时间窗内有没有动过」判断卡住，位移与转角任一满足都算动。两个量都与
当前速度有关，换底盘或换速度档位时要重新核一遍。

## 延伸阅读

- 位姿判据：[位姿进度检查器](05_pose_progress_checker.md)
- 到点判据：[简单目标检查器](01_simple_goal_checker.md)
- 检查器总览：[检查器](../02_checkers.md)
