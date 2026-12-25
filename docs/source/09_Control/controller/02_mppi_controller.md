# MPPI 控制器

采样型模型预测控制：每拍生成两千条候选轨迹，用代价项评分（列表九个，缺省八个生效），按代价加权平均得到控制
序列。它不做梯度求解，因此不存在不收敛问题；代价是固定算力开销，与采样数成正比。

## 问题与适用场景

路径跟踪的难点在约束：速度不能超、加速度不能超、不能撞、要贴着路径走、终点还要对准朝向。
这些要求互相冲突，写成单一目标函数后梯度法容易卡在局部极小。MPPI 换了个思路——不问
「最优解在哪」，而问「一堆随机轨迹里哪几条代价低」，用加权平均把低代价轨迹的优点合起来。

| 场景 | 结论 | 理由 |
|---|---|---|
| 复杂约束下的局部避障 | 首选 | 九项代价可独立调整，无需推导梯度 |
| 算力充足的板端（多核 ARM） | 适合 | 2000 条 × 48 步的前向仿真需要并行度 |
| 单核低算力平台 | 不适合 | 单拍预算被采样吃满 |
| 需要严格可行性证明 | 不适合 | 采样是概率性的，不保证每条轨迹可行 |
| 高速（大于 1.5 m/s） | 谨慎 | 预测时域 2.4 秒对应 3.6 m，需同步延长时域 |

## 数学原理

记状态 $x_t$、控制 $u_t=(v,\omega)$，运动学模型 $x_{t+1}=f(x_t,u_t)$。每拍采样 $N$ 条控制序列：

$$
u_t^{(i)}=\hat u_t+\varepsilon_t^{(i)},\qquad \varepsilon\sim\mathcal N(0,\Sigma)
$$

其中 $\Sigma=\mathrm{diag}(\sigma_v^2,\sigma_\omega^2)$ 由 `vx_std`、`wz_std` 给出。每条序列前向
仿真 $H$ 步（$H$ 为 `time_steps`，步长 `model_dt`），按代价项打分（缺省八个生效），再按 softmax 加权：

$$
S_i=\sum_{t=0}^{H-1}c\bigl(x_t^{(i)},u_t^{(i)}\bigr)
\;+\;\frac{\gamma}{\sigma^{2}}\,\varepsilon^{(i)\top}u^{(i)},\qquad
w_i=\frac{\exp\bigl(-(S_i-S_{\min})/\lambda\bigr)}{\sum_j\exp\bigl(-(S_j-S_{\min})/\lambda\bigr)}
$$

$$
u^{*}=\sum_i w_i\,u^{(i)}
$$

$\lambda$ 是 `temperature`，控制权重的集中程度：越小越接近「只取最优那条」，越大越平均。
$\gamma$ 是 `gamma`，但它**不是折扣因子**。代码里的用法是控制代价项 $\gamma/\sigma^2\cdot
\varepsilon^{\top}u$：惩罚偏离名义控制太多的样本，让输出更平滑。想压低远端时刻的权重，
要改 `time_steps`，改 `gamma` 没有这个作用。输出只取 $u^*$ 的第一段，下一拍重新采样，
这就是滚动时域。

![每拍的五个步骤与九个 critic 的实际权重](../images/fig_mppi_loop.png)

左列五次动作每拍重来一次：采样、前向仿真、打分、softmax 加权、只取第一段。右列是九个
critic 在 `controller.pb.txt` 里的实际权重，其中 `GridObstaclesCritic` 与 `ObstaclesCritic`
都是关闭的。前者的数据源 `/perception/follow/grid` 还没接上；后者不在 `critics` 列表里，根本不会实例化。

![候选轨迹与加权结果](../images/fig_mppi_samples.png)

浅色曲线是候选轨迹，深色是加权后的控制序列。可以看到候选轨迹在障碍附近被压向右侧，
加权结果既避开障碍又不贴着它走。

`critics` 列表里九个代价项分三组，权重在 `controller.pb.txt` 里逐项给出：

| 组 | 代价项 | 默认权重 | 约束什么 |
|---|---|---|---|
| 安全 | `ConstraintCritic` | 4 | 速度、加速度是否越界 |
| 安全 | `CostCritic` | 6 | 代价地图上的通行代价，碰撞代价 1000000 |
| 安全 | `GridObstaclesCritic` | `critical_weight` 12（禁用） | 2.5D 局部栅格，等 `/perception/follow/grid`；另有 `repulsion_weight` 0.6 |
| 目标 | `GoalCritic` | 5 | 与终点距离 |
| 目标 | `GoalAngleCritic` | 3 | 末端朝向 |
| 路径 | `PathAlignCritic` | 2 | 与全局路径的横向对齐 |
| 路径 | `PathFollowCritic` | 10 | 沿路径前进的进度 |
| 路径 | `PathAngleCritic` | 1.5 | 与路径切线方向一致 |
| 路径 | `PreferForwardCritic` | 12 | 偏好前进而非倒车 |

上表的权重都来自 `control/conf/controller.pb.txt`，但配置里的 critic 块不等于加载的 critic。
`CriticManager::loadCritics` 只遍历 `critics` 列表，列表外的块根本不会被 `CreateCriticByName` 取到。

![列表里九个、实际生效八个；右侧是三个配了但从未加载的块](../images/fig_mppi_critic_stack.png)

读这张图看两件事：斜纹那条在列表里但 `enabled: false`，不计入打分；右侧三个块写在配置里却不在列表中。

三层数字对得上：配置里 12 个 critic 块，`critics` 列表 9 个，实际打分 8 个。

| 层次 | 数量 | 含义 |
|---|---|---|
| 配置里的 critic 块 | 12 | 包括三个从未被引用的块 |
| `critics` 列表 | 9 | 只有这些会被实例化，顺序就是评分顺序 |
| 实际打分 | 8 | `GridObstaclesCritic` 被 `enabled: false` 与「无 `grid_map`」两道门挡住 |

两条容易踩的坑：改 `obstacles_critic` 的权重没有任何效果（它不在列表里）；`GridObstaclesCritic` 的 12 是 `critical_weight`，还有一个 `repulsion_weight: 0.6`，两个权重各管一段。

列表留空时不会什么都不加，而是回落到 `CostCritic` 与 `PathFollowCritic` 两项，并打一条告警。

权重不是独立旋钮。`PathFollowCritic` 与 `PathAlignCritic` 调大都会让车更贴路径，但前者
推着往前走、后者把车拉回中线，两者失衡时表现为「走一步、横一下」。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  FP["/follow_path"] --> PR["路径剪枝 prune_distance 1.5 m"]
  PR --> SAMP["采样 2000 条 × 48 步"]
  CM["局部代价地图 + 定位"] --> SAMP
  SAMP --> CR["critic 栈打分"]
  CR --> SM["softmax 加权"]
  SM --> CV["/cmd_vel"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class SAMP,CR,SM process
  class FP,PR,CM,CV data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `mppi_controller` |
| 输入 | `/plan` | 全局路径，经 `PathHandler::transformPath()` 转到车体坐标系 |
| 输入 | 局部代价地图 | 5 m × 5 m 滚动窗口，分辨率 0.05 m |
| 输出 | `/cmd_vel` | `TwistStamped`，20 Hz |
| 可视化 | `/mppi_controller/candidate_trajectories` | 候选轨迹，`visualize: true` 时发布 |
| 可视化 | `/mppi_controller/optimal_path` | 加权后的最优路径 |

| 字段 | 方向 | 含义 |
|---|---|---|
| `path` | 请求 | 待跟踪路径 |
| `controller_id` | 请求 | 控制器标识 |
| `goal_checker_id` | 请求 | 到点判定，MPPI 内部另有一套 `goal_checker` |
| `distance_to_goal` | 反馈 | 到终点距离 |
| `speed` | 反馈 | 当前线速度 |

## 参数

参数定义在 `control/proto/controller_options.proto` 的 `mppi_controller_options`，默认值取自 `control/conf/controller.pb.txt`。

下表第三列是另一回事：它是 `Optimizer::getParams` 里的兜底值，只在
配置缺失或写 0 时生效。两套值差得不小，照配置估算但实际用了兜底，
轨迹会明显不同。

| 参数 | `controller.pb.txt` | 代码兜底 | 差异 |
|---|---|---|---|
| `ax_max` / `ax_min` | 1.2 / -1.5 | 3.0 / -3.0 | 兜底宽 150% 以上 |
| `az_max` | 2.5 | 3.5 | 兜底更猛 |
| `time_steps` | 48 | 56 | 预测窗口长 17% |
| `temperature` | 0.22 | 0.3 | 兜底更平均 |
| `vx_max` / `vx_min` | 0.8 / -0.15 | 0.5 / -0.35 | 方向相反 |
| `wz_max` | 2.2 | 1.9 | 兜底转得更慢 |
| `vx_std` / `wz_std` | 0.12 / 0.35 | 0.2 / 0.4 | 采样更分散 |
| `iteration_count` | 2 | 1 | 兜底只采一轮 |
| `retry_attempt_limit` | 3 | 1 | 兜底容错更少 |

参数名和缺省写法也有隐雷：`vx_min` 用 `has_vx_min()` 判断是否存在，因为 0 是
合法的「禁止倒车」；其余大多数用 `!= 0.0`，写 0 会被当成「未设」回到兜底。
想禁止倒车只能改 `vx_min`；想关掉横向速度改 `vy_max: 0` 无效。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `batch_size` | int，2000 | 每拍采样轨迹数 | 降到 500 时抖动明显；升到 4000 算力翻倍、收益递减 |
| `time_steps` | int，48 | 预测步数 | 时域等于 `time_steps × model_dt`，默认 2.4 s；缩短后看不到远处障碍 |
| `model_dt` | double，0.05 | 单步时长，秒 | 必须等于控制周期；不一致时预测与实际错位，表现为系统性超调 |
| `temperature` | double，0.22 | softmax 温度 | 调小趋近于取最优单条，轨迹更激进；调大则平均过度，转弯迟滞 |
| `gamma` | double，0.015 | 控制代价系数（非折扣） | 调大后输出更平滑；调到很大时不敢偏离名义控制，绕障变迟钝 |
| `vx_max` | double，0.8 | 前进速度上限 | 超过底盘能力时跟踪误差累积 |
| `vx_min` | double，-0.15 | 倒车速度下限 | 设为 0 则完全禁止倒车，窄处脱困能力下降 |
| `vy_max` | double，0.5 | 横向速度上限 | 差速底盘无效，全向底盘才需要 |
| `wz_max` | double，2.2 | 角速度上限 | 过大时转向指令被底盘截断 |
| `vx_std` | double，0.12 | 线速度采样标准差 | 过小时采样多样性不足，容易卡在局部；过大则轨迹发散 |
| `wz_std` | double，0.35 | 角速度采样标准差 | 同上 |
| `iteration_count` | int，2 | 采样、打分、更新三步整体重跑几轮 | 每轮重新采 `batch_size` 条，耗时与两者乘积成正比 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `motion_model` | string，`DiffDrive` | 运动学模型 | 与底盘不符时预测轨迹与真实运动分离 |
| `ax_max` / `ax_min` | double，1.2 / -1.5 | 纵向加速度边界 | 超过实际能力时约束 critic 形同虚设 |
| `ay_max` / `ay_min` | double，1.2 / -1.5 | 横向加速度边界 | 全向底盘才生效 |
| `az_max` | double，2.5 | 角加速度边界 | 过大会让转向指令突变 |
| `ackermann_constraints.min_turning_r` | double，0.2 | 最小转弯半径 | 阿克曼底盘必须按实际轴距填写 |
| `path_handler.prune_distance` | double，1.5 | 路径剪枝距离 | 过大把前方弯道剪掉，过小则频繁重算 |
| `retry_attempt_limit` | int，3 | 无有效指令时的重试次数 | 与 `failure_tolerance` 一起决定失败判定时机 |
| `open_loop` | bool，false | 是否按开环方式执行 | 打开后不修正跟踪误差 |

## 使用指南

```bash
autolink action send_goal /follow_path \\
  '{"controller_id": "mppi_controller"}' \\
  --type automsgs.actions.FollowPathAction.Goal
```

调整顺序建议从采样与温度开始，最后才动 critic 权重：

```text
1. model_dt 与控制频率对齐（0.05 ⇔ 20 Hz）
2. batch_size 与 time_steps 按算力定，先保证单拍不超 50 ms
3. temperature 调轨迹集中度
4. 最后按现象调单个 critic 权重
```

打开可视化可以直接看到候选轨迹的分布，这是排查「为什么选了这条」的唯一手段：

```bash
autolink channel info /mppi_controller/candidate_trajectories
autolink channel hz /cmd_vel
```

`visualize: true` 时 `trajectory_visualizer` 的 `time_step: 3`、`trajectory_step: 5` 决定
发布密度；轨迹点太多会拉低 autoviz 帧率。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 车身抖动 | `batch_size` 不足或权重冲突 | 提高到 3000，检查 `PathAlignCritic` 与 `PathFollowCritic` 的比例 |
| 贴墙行驶 | `CostCritic` 权重过低 | 提高 `cost_critic.cost_weight`，或降低 `CostCritic.cost_power` |
| 频繁倒车 | `PreferForwardCritic` 未生效 | 检查其权重是否为 12 |
| 到点不转向 | `GoalAngleCritic` 权重低 | 提高 `goal_angle_critic.cost_weight` |
| 单拍耗时超过 50 ms | `batch_size` 或 `time_steps` 过大 | 降到 1000 × 40，再逐步加回 |
| 预测与执行错位、超调 | `model_dt` 与控制频率不一致 | 把 `model_dt` 改成 `1/controller_frequency` |
| 起步时轨迹朝反方向 | 采样方差过大 | 降低 `vx_std` 到 0.1 |

## 小结

MPPI 用采样加评分替代求解：九个代价项决定行为倾向，三组权重需要一起调，`temperature`
决定输出集中度，`model_dt` 必须与控制频率严格一致。它适合约束复杂、算力充足的场景。

## 延伸阅读

- 几何跟踪：[Graceful 控制器](01_graceful_controller.md)
- 受约束的纯跟踪：[RPP 控制器](03_rpp_controller.md)
- 局部代价地图：[控制架构](../01_architecture.md)
- 到点判定：[检查器](../02_checkers.md)
