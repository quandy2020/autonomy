# Policy 控制器

策略型控制器把控制当成推理问题：把路径、激光与点云编码成固定维度的张量，交给模型输出控制量。
它既能跑单次前向的策略网络，也能跑扩散模型的多步去噪，还能接 SanD-Planner 的 B 样条
扩散。实现位于 `control/controller/policy_controller/`。

![观测维度、三种推理路径与出口过滤](../images/fig_policy_paths.png)

左边是必须与 ONNX 图逐维对上的五个观测，中间是 `mode` 决定的三条路径，右边是出口处的四道
闸与失败策略。形状错配要到推理时才报错——这是排查中最容易走弯路的地方。

## 问题与适用场景

几何控制器把「怎么走」写成规则，规则之外的场景只能靠调参。策略控制器把规则换成从数据里
学到的映射：同一套权重可以在复杂地形里同时处理贴边、绕障与通过窄口。代价是输入形状必须
与训练时完全一致，且无法解释输出。

| 场景 | 结论 | 理由 |
|---|---|---|
| 已验证场景、分布与训练一致 | 适合 | 行为接近训练集表现 |
| 场景频繁变化、分布外 | 不适合 | 无法评估输出可信度，只能回退 |
| 需要可解释行为 | 不适合 | 中间层没有语义 |
| 传感器配置固定 | 适合 | 维度与通道不能变 |
| 需要多候选采样 | 适合 | 扩散模式可一次生成多条候选 |

## 数学原理

策略控制器有三条推理路径，由 `inference_mode` 与动作空间决定。

单次前向（`INFERENCE_SINGLE_SHOT`）把拼接后的观测直接映射到控制量：

$$
u_t=\pi_\theta\bigl(o_t\bigr),\qquad
o_t=\bigl[\text{path}_{20},\ \text{laser}_{180},\ \text{bev},\ \text{cloud}_{2048}\bigr]
$$

扩散（`INFERENCE_DIFFUSION`）从噪声出发，迭代去噪得到动作序列：

$$
x^{(k-1)}=x^{(k)}-\eta\,\varepsilon_\theta\bigl(x^{(k)},k,o_t\bigr),\qquad k=K\ldots 1
$$

侧车文件（`config_path` 指向的那份）里 `mode` 取 `INFERENCE_SINGLE_SHOT` 或
`INFERENCE_DIFFUSION`，动作类型 `action.type` 取 `ACTION_SPACE_SAND_PLANNER` 时进入 SanD 路径。
仓库自带的 toy 侧车里是 `steps: 1`、`horizon: 8`、`candidates: 8`、`ddim: true`，只用于冒烟测试。

`Diffusion.steps` 是去噪步数，`prediction_type` 决定网络输出的是干净动作（SAMPLE）、噪声
（EPSILON）还是速度（VELOCITY）；`candidates` 大于 1 时每拍并行跑多个独立的逆向过程，
再由代价挑选。`execute_index` 指定从序列的第几步取出 `Twist` 下发，这是能提前把「未来动作」
变成「当前动作」的关键参数。

SanD 模式（`ACTION_SPACE_SAND_PLANNER`）在控制点上扩散，扩散完成后再用 ESDF 代价挑选
曲线，沿选中曲线输出 `Twist`。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A[path / laser / costmap / depth] --> B[观测编码 observation_*]
  B --> C{推理模式}
  C -->|single shot| D[单次前向]
  C -->|diffusion| E[K 步去噪]
  E --> F[多候选 + 代价挑选]
  D --> G[动作 → Twist]
  F --> G
  G --> H[安全滤波]
  H --> I["/cmd_vel"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class D,E,F,G,H process
  class A,B,I data
  class C decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 数据流与接口

| 接口 | 名称 | 说明 |
|---|---|---|
| action | `/follow_path` | `controller_id` 填 `policy_controller` |
| 输入 | `/plan` | 参考路径，采样成 `path_points` 个点 |
| 输入 | `/scan` | 激光，分成 `laser_bins` 个扇区 |
| 输入 | `/camera/depth/image_raw` | 深度图，SanD 模式使用 |
| 输入 | `/perception/lidar_bev` | 预计算 BEV 栅格（可选） |
| 输入 | `/perception/policy_raw` | 直接注入的原始张量（可选） |
| 输出 | `/cmd_vel` | `TwistStamped` |
| 诊断 | `/policy_controller/diagnostics` | 推理耗时、失败计数 |
| 重载 | `/policy_controller/reload_config` | 运行中重新加载配置 |

模型的每个输入张量在配置里绑定一个 `ObservationModality`，名称必须与 ONNX 图一致。
维度不匹配的报错通常发生在推理时而不是加载时，这是排查中最容易走弯路的地方。

## 参数

参数定义在 `control/proto/policy_controller.proto`，默认值取自
`control/conf/controller.pb.txt` 的 `policy_controller_options` 段。生产环境的收紧配置在
`control/conf/policy_controller_production.pb.txt`，用 `max_obs_age: 0.5`、
`infer_timeout: 0.04` 这种更严格的值。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `config_path` | string，沙盘示例 | 策略配置侧车文件 | 路径错时加载失败，控制器不可用 |
| `path_points` | int，20 | 路径采样点数 | 与训练不一致时输出失真 |
| `laser_bins` | int，180 | 激光分箱数 | 同上 |
| `point_cloud_points` | int，2048 | 点云采样点数 | 同上 |
| `max_obs_age` | double，6.0 | 观测最大时龄，秒 | 过大时模型基于过期数据决策 |
| `max_obs_skew` | double，3.0 | 多源观测时间差上限，秒 | 过大会融合不同时刻的世界 |
| `infer_timeout` | double，1.0 | 单次推理超时，秒 | 过大时超时迟迟不判，控制停摆 |
| `max_consecutive_failures` | int，5 | 连续失败上限 | 过大时持续输出零速而不报错 |
| `hold_on_failure` | bool，true | 失败时保持零速 | 关闭后失败会继续下发上一条指令 |
| `transform_tolerance` | double，0.2 | 变换查询容忍 | 过小在 TF 抖动时整拍失败 |

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `collision_check` | bool，true | 是否做碰撞校验 | 关闭后模型输出可能直接撞障碍 |
| `collision_distance` | double，0.2 | 碰撞校验的前视距离 | 过大在窄道里否决所有转向 |
| `use_footprint_collision` | bool，false | 是否用足迹而非半径 | 打开后与已膨胀的代价地图重复计入 |
| `near_goal_distance` | double，0.6 | 接近终点的判定距离 | 过小到点前不减速 |
| `near_goal_speed_scale` | double，0.3 | 接近终点的速度缩放 | 过大冲过终点 |
| `goal_xy_tolerance` | double，0.25 | 终点位置容差 | 同上 |
| `missing_modality_grace` | double，0.0 | 缺失模态的宽限时长，秒 | 为 0 时任一输入缺失立即失败 |
| `missing_modality_policy` | string，`FAIL` | 缺失模态处理：FAIL / ZERO_FILL | ZERO_FILL 会让模型在缺数据时输出近似行为 |
| `sand_replan_period` | double，0.2 | SanD 模式重规划周期，秒 | 过大时反应慢 |

## 使用指南

先确认侧车配置与模型文件都在，再启动控制器：

```bash
cat autonomy/control/conf/policy_config_sand_planner_example.pb.txt
autolink node info controller_server
autolink channel info /policy_controller/diagnostics
```

`diagnostics` 里能直接看到单次推理耗时与失败计数，这是判断能否达到控制频率的唯一依据：

```bash
autolink channel hz /cmd_vel
autolink channel echo /policy_controller/diagnostics
```

运行中换模型不必重启，往 `/policy_controller/reload_config` 发一条消息即可。前提是新配置的
输入张量名称与旧的一致，否则重载后第一次推理就会失败。

三条失效策略都倾向于停车：推理超时计数加一且输出零速，连续失败达 `max_consecutive_failures`
后停用该控制器，观测过旧直接拒绝推理。原因是模型输出的可信度无法评估，继续执行比停车更危险。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 加载失败 | 配置或模型路径错 | 用绝对路径核对，检查 ONNX 输入名 |
| 输出恒定不变 | 观测通道没有更新 | 检查对应 topic 是否有数据 |
| 行为怪异、贴墙 | 场景超出训练分布 | 回退到几何控制器 |
| 频繁超时 | 推理过慢或 `infer_timeout` 过小 | 降低推理频率或放宽超时 |
| 一到窄口就停 | `collision_distance` 过大 | 降到 0.1 |
| 启动即报形状错误 | `path_points` 等维度与训练不一致 | 按训练配置逐项核对 |

## 小结

Policy 控制器把控制变成推理：输入形状必须与训练一致，观测必须新鲜，失败必须回退。它适合
分布稳定的场景，不适合需要解释或频繁变化的场景。三条失效策略都倾向于停车，这是刻意设计。

## 延伸阅读

- 感知一体的优化型：[NeuPAN 控制器](05_neupan_controller.md)
- 采样型的经典做法：[MPPI 控制器](02_mppi_controller.md)
- 训练与导出的完整流程：[DeFM 与 SanD 训练](10_defm_sand_training.md)
