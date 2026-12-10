# MPPI 控制器

采样型模型预测控制：每拍生成两千条候选轨迹，用九个代价项评分，按代价加权平均得到控制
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
仿真 $H$ 步（$H$ 为 `time_steps`，步长 `model_dt`），按九个代价项打分，再按 softmax 加权：

$$
S_i=\sum_{t=0}^{H-1}\gamma^{t}\,c\bigl(x_t^{(i)},u_t^{(i)}\bigr),\qquad
w_i=\frac{\exp\bigl(-(S_i-S_{\min})/\lambda\bigr)}{\sum_j\exp\bigl(-(S_j-S_{\min})/\lambda\bigr)}
$$

$$
u^{*}=\sum_i w_i\,u^{(i)}
$$

$\lambda$ 是 `temperature`，控制权重的集中程度：越小越接近「只取最优那条」，越大越平均。
$\gamma$ 是 `gamma`，让靠后的时刻权重略低，抑制远端预测误差。输出只取 $u^*$ 的第一段，
下一拍重新采样，这就是滚动时域。

![候选轨迹与加权结果](../images/fig_mppi_samples.png)

浅色曲线是候选轨迹，深色是加权后的控制序列。可以看到候选轨迹在障碍附近被压向右侧，
加权结果既避开障碍又不贴着它走。

九个代价项分三组，权重在 `controller.pb.txt` 里逐项给出：

| 组 | 代价项 | 默认权重 | 约束什么 |
|---|---|---|---|
| 安全 | `ConstraintCritic` | 4 | 速度、加速度是否越界 |
| 安全 | `CostCritic` | 6 | 代价地图上的通行代价，碰撞代价 1000000 |
| 安全 | `GridObstaclesCritic` | 12（关闭） | 2.5D 局部栅格，等 `/perception/follow/grid` |
| 目标 | `GoalCritic` | 5 | 与终点距离 |
| 目标 | `GoalAngleCritic` | 3 | 末端朝向 |
| 路径 | `PathAlignCritic` | 2 | 与全局路径的横向对齐 |
| 路径 | `PathFollowCritic` | 10 | 沿路径前进的进度 |
| 路径 | `PathAngleCritic` | 1.5 | 与路径切线方向一致 |
| 路径 | `PreferForwardCritic` | 12 | 偏好前进而非倒车 |

权重不是独立旋钮。`PathFollowCritic` 与 `PathAlignCritic` 调大都会让车更贴路径，但前者
推着往前走、后者把车拉回中线，两者失衡时表现为「走一步、横一下」。

## 数据流与接口

```text
/follow_path ──▶ 路径剪枝（prune_distance 1.5 m）
                        │
局部代价地图 + 定位 ──▶ 采样 2000 条 × 48 步
                        │
                 九个 critic 打分 → softmax 加权
                        │
                     /cmd_vel
```

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `mppi_controller` |
| 输入 | `/plan` | 全局路径，经 `transform_global_plan` 转到车体坐标系 |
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

参数定义在 `control/proto/controller_options.proto` 的 `mppi_controller_options`，默认值取自
`control/conf/controller.pb.txt`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `batch_size` | int，2000 | 每拍采样轨迹数 | 降到 500 时抖动明显；升到 4000 算力翻倍、收益递减 |
| `time_steps` | int，48 | 预测步数 | 时域等于 `time_steps × model_dt`，默认 2.4 s；缩短后看不到远处障碍 |
| `model_dt` | double，0.05 | 单步时长，秒 | 必须等于控制周期；不一致时预测与实际错位，表现为系统性超调 |
| `temperature` | double，0.22 | softmax 温度 | 调小趋近于取最优单条，轨迹更激进；调大则平均过度，转弯迟滞 |
| `gamma` | double，0.015 | 时间折扣 | 调大后远端代价权重下降，提前规避能力减弱 |
| `vx_max` | double，0.8 | 前进速度上限 | 超过底盘能力时跟踪误差累积 |
| `vx_min` | double，-0.15 | 倒车速度下限 | 设为 0 则完全禁止倒车，窄处脱困能力下降 |
| `vy_max` | double，0.5 | 横向速度上限 | 差速底盘无效，全向底盘才需要 |
| `wz_max` | double，2.2 | 角速度上限 | 过大时转向指令被底盘截断 |
| `vx_std` | double，0.12 | 线速度采样标准差 | 过小时采样多样性不足，容易卡在局部；过大则轨迹发散 |
| `wz_std` | double，0.35 | 角速度采样标准差 | 同上 |
| `iteration_count` | int，2 | 每拍优化迭代次数 | 提高可改善结果，但单拍耗时成倍增加 |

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
