# 控制器总览

工厂里认识 7 个控制器类，仓库默认挂载 5 个。按决策方式分三类：几何跟踪、优化求解、学习
策略。本页给出每类的代表参数与适用边界。

![控制器加载与请求侧选择](images/fig_controller_select.png)

图里三件事决定了「配了却没生效」：类名要在工厂的 if 链里，id 要写进 `controller_plugins`，
请求里的 id 要与注册的那个一致。三者任一错，症状各不同：类名错是启动日志少一行
`Created controller plugin`；id 与请求不一致是请求抛 `InvalidController`；两者都对但请求没写
id，跑的就是默认的 `mppi_controller`。

## 三类对比

![七个控制器各记四个数](images/fig_ctrl_params.png)

这张卡片图只保留能横向比较的四个数：预测多长、每拍算多少、速度上限、最常调的那一项。逐项含义
与「调错的后果」写在各控制器自己的页里；第七个（RPP）没有配置块，默认不挂载。

| 类别 | 控制器 | 决策方式 | 算力 | 默认挂载 |
|---|---|---|---|---|
| 几何跟踪 | Graceful、纯跟踪 | 解析几何 | 低 | Graceful 挂载，纯跟踪不挂 |
| 优化求解 | MPPI、NMPC、Sando | 采样或求解 | 中到高 | 三个都挂 |
| 学习策略 | Policy、NeuPAN | 模型推理 | 依模型 | Policy 挂载，NeuPAN 注释掉 |

第三类需要外部产物（训练权重或模型文件），前两类只需配置。这也是 NeuPAN 默认不挂载的
原因：没有模型文件时挂上只会让启动多一条失败日志。

## 数据流与接口

控制器只负责「位姿 + 路径 → 速度」，其余判断在它两侧：上游给路径，下游由检查器决定何时停。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["全局路径 + 当前位姿 + 本地代价地图"] --> B["ControllerServer 每拍第 5 步<br/>调用控制器"]
  B --> C["速度指令：原生通道"]
  C --> D["检查器判到点与进度"]
  D -->|到点| E["结束本段"]
  D -->|未到点| F["继续下一拍"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class B,D,E,F process
  class A,C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 缺了会怎样 |
|---|---|---|
| 路径 | 全局规划给出的 `Path` | 控制器无参考，本拍返回失败 |
| 位姿 | map 系的当前位姿 | 容忍窗内重试，超窗抛 `ControllerTFError` |
| 实测速度 | 原生通道的当前速度 | 取不到直接抛错，不伪造零速 |
| 代价地图 | 已膨胀的本地窗口 | 避障 critic 退化，只剩几何跟踪 |

| 输出 | 内容 | 说明 |
|---|---|---|
| 速度 | 线速度与角速度 | 原生通道被拒时改写零速并报错 |
| 诊断 | critic 代价、候选轨迹 | 仅在 `visualize` 打开时发布 |

速度不经过平滑器：架构页的六步里没有平滑环节，加速度限制由控制器内部的 critic 与底盘门控承担。
需要额外的变化率限制时，得自己接在发布之前。

## Graceful

几何跟踪的代表：按前视点与曲率生成速度。参数与失败模式见 [Graceful 控制器](controller/01_graceful_controller.md)。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `slowdown_radius` | double，1.5 m | 进入该半径开始减速 | 过小到点前才减速，容易急停；过大全程龟速 |
| `deceleration_max` | double，2.5 m/s² | 减速度上限 | 超过底盘能力时刹不住；过小则制动拖长 |
| `initial_rotation` | bool，配置 true / 代码缺省 false | 起步先转向 | 关闭后起步画弧，窄处容易蹭墙 |
| `prefer_final_rotation` | bool，配置 true / 代码缺省 false | 到点前先转向 | 关闭后到点绕圈，难对准朝向 |
| `rotation_scaling_factor` | double，0.5 | 转向速度缩放 | 调大转向更快，但容易过冲 |
| `transform_tolerance` | double，0.1 s | 变换查询容忍 | 过小在 TF 抖动时丢帧，控制断续 |

两个「旋转」参数决定行为形态：开启初始旋转会先转后走，路径更像人开车；关闭则边走边转，
路径更短但对跟踪精度要求高。

## MPPI

采样型最优控制：不解析求解，而是撒一批候选控制序列、前向积分、按代价加权平均。五步里有两个
标量决定它的性格——`gamma` 管平滑，`temperature` 管果断。噪声模型与完整参数见 [MPPI 控制器](controller/02_mppi_controller.md)。

![gamma 与 temperature 各自作用在哪一步](images/fig_mppi_temperature.png)

左图是 softmax 权重随代价的衰减：同一个代价差，`temperature` 从 0.3 降到 0.22，第二名样本的
权重会掉一个数量级。右图五步标出了两个参数加入的位置——`gamma` 在第四步加进代价，
`temperature` 在第五步做归一化。

### 五步计算

设采样噪声序列 $\varepsilon_i$、基础控制序列 $u$，第 $i$ 条候选为 $u+\varepsilon_i$：

$$
c_i=\underbrace{\sum_{k} w_k\, c_k(\tau_i)}_{\text{九个 critic}}
+\underbrace{\frac{\gamma}{\sigma^{2}}\sum_{t}\varepsilon_{i,t}\,u_{t}}_{\text{控制代价}},
\qquad
w_i=\frac{\exp\!\bigl(-(c_i-c_{\min})/T\bigr)}{\sum_j \exp\!\bigl(-(c_j-c_{\min})/T\bigr)}
$$

$$
u^{\star}=\sum_i w_i\,(u+\varepsilon_i)
$$

先减 $c_{\min}$ 再取指数，是为了避免 $c$ 很大时 $e^{-c/T}$ 下溢成 0；这一步在 `optimizer.cpp` 里
写作 `costs_normalized = costs - costs.minCoeff()`。

### gamma 不是折扣因子

源码里 `gamma` 只出现在三处，形式都是

$$
\Delta c=\frac{\gamma}{\sigma_{vx}^{2}}\sum_t \varepsilon_{vx,t}\,u_{vx,t}
$$

它惩罚的是「控制量偏离均值」的**幅度**，与时间折扣无关。把它当 $\gamma^{t}$ 理解会得出完全相反的
结论：调大它不会「更看重近期」，而是让输出更贴均值、更平滑、更不爱走极端。

### 参数

同一份配置里往往同时存在「仓库配置值」与「代码缺省值」，改之前要确认改的是哪一层：

| 参数项 | 仓库配置值 | 代码缺省值 | 作用与调错的后果 |
|---|---|---|---|
| `time_steps` | 48 | 56（配 0 时回落） | 预测步数；调大看得远但采样更慢，调小反应快但易短视 |
| `model_dt` | 0.05 s | 0.05 s | 单步时长；与控制频率不一致会超调或滞后 |
| `batch_size` | 2000 | 2000 | 每拍样本数；调小省算力但方差大，调大噪声覆盖更好 |
| `iteration_count` | 2 | 1 | 每拍迭代次数；>1 相当于用上一轮结果再采一次 |
| `temperature` | 0.22 | 0.3 | softmax 温度；偏小接近贪心、易抖，偏大过于平均、窄缝犹豫 |
| `gamma` | 0.015 | 0.015 | 控制代价系数；偏大动作更平滑但跟踪变松，偏小则动作生硬 |
| `vx_std` | 0.12 | 0.2 | 线速度采样标准差；偏小搜不到绕行方案 |
| `wz_std` | 0.35 | 0.4 | 角速度采样标准差；偏小转不过窄弯 |
| `vx_max` | 0.8 | 0.5 | 线速度上限；与底盘实际能力不符时规划出的速度跟不上 |
| `vx_min` | -0.15 | -0.35 | 倒车速度下限；配 0 表示禁止倒车 |
| `wz_max` | 2.2 | 1.9 | 角速度上限 |
| `ax_max` / `ax_min` | 1.2 / -1.5 | 3.0 / -3.0 | 加速度约束；仓库值更保守，接近真实底盘 |

「代码缺省」不是「实际生效值」：只要配置里写了字段，就以配置为准。反过来，配置里删掉某一行，
参数会悄悄回到代码缺省，行为随之改变。

### critic 栈

九个 critic 按 `controller.pb.txt` 的 `critics` 列表顺序求值，各自带独立权重子块：

| 顺序 | critic | 管什么 |
|---|---|---|
| 1 | `ConstraintCritic` | 违反速度/加速度约束 |
| 2 | `CostCritic` | 代价地图上的通行代价 |
| 3 | `GridObstaclesCritic` | 栅格障碍距离（缺省禁用） |
| 4 | `GoalCritic` | 与目标的距离 |
| 5 | `GoalAngleCritic` | 到达时的朝向 |
| 6 | `PathAlignCritic` | 与全局路径的对齐 |
| 7 | `PathFollowCritic` | 沿路径前进的比例 |
| 8 | `PathAngleCritic` | 与路径切向的夹角 |
| 9 | `PreferForwardCritic` | 少倒车 |

权重决定「贴路径」与「避障」的取舍。关掉某一个只会少一项代价，不会报错——症状是行为变差，
不是启动失败。

## NMPC

非线性模型预测：显式写出动力学约束与代价，求解一次优化。求解器、权重与约束的逐项含义见 [NMPC 控制器](controller/04_nmpc_controller.md)。

| 特点 | 说明 |
|---|---|
| 约束表达 | 速度与加速度上限可直接写入 |
| 求解时间 | 与预测步数相关 |
| 初值敏感 | 初值差时可能不收敛 |

## Sando

面向动态障碍的控制器，核心是针对移动障碍的速度限制（`obst_max_vel`）。时空走廊的构造与求解细节见 [Sando 控制器](controller/06_sando_controller.md)。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `obst_max_vel` | double，0.8 m/s | 动态障碍的速度上界估计 | 偏大会过度保守，偏小则来不及避让 |

该值偏大会让控制器过度保守，偏小则来不及避让。

## 学习策略

| 控制器 | 输入 | 依赖 |
|---|---|---|
| [Policy](controller/07_policy_controller.md) | 局部观测与目标 | 训练权重 |
| [NeuPAN](controller/05_neupan_controller.md) | 点云与目标 | 模型文件与运行时 |

两者都需要额外的模型产物与版本管理。部署时应把模型文件与二进制一同记录版本。

## 选择建议

| 场景 | 建议 |
|---|---|
| 板端单核、路径平顺 | Graceful |
| 通用室内、需要避障 | MPPI |
| 明确速度与加速度约束 | NMPC |
| 人机混行、动态障碍 | Sando |
| 已验证的策略模型 | Policy |

## 使用指南

控制器由控制进程按 `controller_plugins` 加载，再由跟随请求里的 `controller_id` 选中；两者都不写
时用配置里的缺省。单起控制进程：

```bash
export AUTONOMY_CONF_PATH=$PWD/src/autonomy/autonomy/control/conf
autonomy.control --conf=autonomy.pb.txt
```

换控制器要同时满足三件事，缺一件的表现各不相同：

| 条件 | 位置 | 不满足时 |
|---|---|---|
| 类名在工厂的 if 链里 | `controller_server.cpp` | 启动少一行 `Created controller plugin` |
| id 写进 `controller_plugins` | `conf/controller.pb.txt` | 请求该 id 抛 `InvalidController` |
| 请求里的 id 与注册一致 | 跟随目标的 `controller_id` | 静默跑缺省控制器 |

第三条最难发现：不填 id 不会报错，行为却和预期不同。验证方法是换控制器后看日志里的实际类名，
而不是看请求是否成功。

```bash
autolink channel hz /cmd_vel        # 应有 20 Hz 左右输出
autolink channel echo /odom         # 位置应朝目标收敛
```

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动报 `InvalidController` | 请求的 id 未挂载 | 补 `controller_plugins` 或改请求 |
| 起步一顿一顿 | 控制器频率与 `model_dt` 不一致 | 两者按 1/period 对齐 |
| 到点后顶墙 | 进度检查器时限过长 | 调 `movement_time_allowance` |
| 窄道反复倒车 | MPPI 采样方差过小 | 调大 `vx_std` / `wz_std` |
| 速度被削平 | 底盘门控限幅低于控制器输出 | 对齐 `max_linear_speed` |
| 换控制器无效果 | 请求未带 id，走了缺省 | 在目标里显式指定 id |

## 小结

七个实现的差别在决策方式：解析、采样、求解、推理。选型先看算力与是否动态障碍，再看
是否需要显式约束。默认只挂五个：不需要的实现不必挂载，挂上就多一个实例、多一份配置要维护。

## 延伸阅读

- 逐参数调优：[MPPI 控制器](controller/02_mppi_controller.md)
- 平滑：[速度平滑器](03_velocity_smoother.md)
- 到点判定：[检查器](02_checkers.md)

接下来读：[机械臂操作栈（automanip）](05_manipulation.md)。
