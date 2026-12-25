# Argus 激光–惯性 Voxel-SLAM

Argus 是仓库内的激光–惯性里程计后端：`ArgusNode` 订阅 `/imu` 与 `/points`，由 Voxel-SLAM 做纯 LIO。图像不参与估计，`--argus_image_topic` 仍被接受但不消费。进程开关 `--localization_mode=argus`，配置固定写 `pipeline: voxel_slam`。

适合 IMU + 点云为主的场景；Oxford Spires、HILTI 与 autosim 都有配套配置。完整步骤（数据转换、回放、验收口径与故障排查）见源码树 `autonomy/localization/docs/05_argus.md`。

![预积分、体素地图、配准、回环与三个可用预设](images/fig_argus_pipeline.png)

左图是四段流水线：IMU 给出帧间相对运动，体素地图提供可查询的地图面元，scan-to-map 用点到面 ICP
收敛位姿，回环与 GBA 可选。右图点出一个容易踩空的地方——`config/` 下六个预设名里有三个是
**0 字节空文件**，按名字引用会得到一份空配置。


## 数学原理

激光惯性里程计要同时回答两件事：帧间怎么动，局部地图长什么样。前者靠 IMU 预积分，后者靠体素里的
平面拟合，两者在一次 scan-to-map 里合成一个最小二乘问题。

**IMU 预积分。** 关键帧 $i$ 到 $j$ 之间，把去偏置后的角速度与加速度按 IMU 采样间隔逐段积分，得到
与起始状态无关的增量 $\Delta R_{ij}$、$\Delta v_{ij}$、$\Delta p_{ij}$。残差写成

$$
\mathbf{r}_{\Delta R} = \mathrm{Log}\big(\Delta R_{ij}^{\top} R_i^{\top} R_j\big), \qquad
\mathbf{r}_{\Delta v} = R_i^{\top}\big(v_j - v_i - g\Delta t\big) - \Delta v_{ij}
$$

$$
\mathbf{r}_{\Delta p} = R_i^{\top}\Big(p_j - p_i - v_i\Delta t - \tfrac{1}{2}g\Delta t^{2}\Big) - \Delta p_{ij}
$$

三项在因子图里合成一个 IMU 因子，权重由 `voxel/imu_coef` 控制。偏置按随机游走建模，方差按**每秒**
给，不按每个 IMU 样本给：`bias_gyro_random_walk` 与 `bias_accel_random_walk` 都是 1e-4。

**平面拟合。** 每个体素只累积一阶矩与二阶矩：

$$
v = \sum_k p_k, \qquad P = \sum_k p_k p_k^{\top}, \qquad
c = \frac{v}{N}, \qquad \Sigma = \frac{P}{N} - c\,c^{\top}
$$

对 $\Sigma$ 做特征分解得 $\lambda_0 \le \lambda_1 \le \lambda_2$。$\lambda_0 <$ `min_eigen_value`（缺省 0.01）
判为平面，法向取 $\lambda_0$ 对应的特征向量。只存矩的好处是体素合并、分裂、坐标变换都不必回访原始点，
平面可以增量维护。

**配准。** 当前帧点 $p_i$ 与地图平面 $(n_i, q_i)$ 的残差是点到面距离：

$$
r_i = n_i^{\top}\big(R\,p_i + t - q_i\big)
$$

把残差对增量 $\delta\xi = [\delta\theta,\ \delta t]$ 线性化，雅可比 $J_i = \big[(p_i \times n_i)^{\top},\ n_i^{\top}\big]$，
法方程为

$$
H\,\delta\xi = -b, \qquad H = \sum_i J_i^{\top} J_i, \qquad b = \sum_i J_i^{\top} r_i
$$

`icp_eigval`（缺省 0.01）守的是 $H$ 的最小特征值：$\lambda_{\min}(H)$ 太小，说明这组对应在某个方向上
没有约束，继续解只会把位姿推向任意方向。退化计数超过 `degrade_bound`（缺省 50）就判整帧发散。

点的不确定度由测距噪声与波束角噪声给出：`OdometryConfig` 里 `dept_err` 取 0.05 m、`beam_err` 取 0.2 rad，
进 `InitPointVars` 生成每个点的协方差，再折算成配准时该点的权重。

**回环与全局优化。** 回环用三角描述子检索候选，命中后在因子图里加回环因子，再交给 GBA；窗口、合并粒度
与迭代次数分别由 `gba_local_win`、`gba_merge_size`、`gba_maximum_iteration_count` 控制。

## 数据流与接口

1. 静止初始化：攒够 `initialization/min_imu_samples`（缺省 20）个样本，估重力方向与初始偏置。
2. 预积分：帧间积分出增量与协方差，偏置随机游走按每秒计入。
3. 去畸变：`points_have_timestamps` 为真时按逐点相对时间插值位姿，把一帧点云拉回采集时刻。
4. scan-to-map：在体素地图里取对应平面，解法方程得到当前帧位姿；退化计数超限即判发散。
5. 关键帧与体素更新：新点写入体素，一阶、二阶矩增量更新，平面据特征值重建。
6. 局部 BA：窗口内的位姿与 IMU 因子联合优化；`enable_gravity_ba` 打开时再加重力约束。
7. 回环与 GBA：命中回环后做全局优化并重算受影响体素，收尾耗时主要花在这一步。
8. 输出：位姿进 `/argus/odometry`，轨迹与地图分别进 `/argus/trajectory`、`/argus/cloud_map`，`/tf` 由位姿派生。


| 方向 | 通道 | 说明 |
|------|------|------|
| 入 | `/imu`、`/points` | 必须；帧名与外参要和 yaml 一致 |
| 入 | `/camera/rgb/image_raw` | 可选，当前不参与估计 |
| 出 | `/argus/odometry` | 当前位姿 |
| 出 | `/argus/trajectory` | 估计轨迹（显示缓冲有上限，验收用落盘文件） |
| 出 | `/argus/cloud_map` | 世界系体素地图（节点默认 leaf 0.25 m） |
| 出 | `/argus/cloud_registered` | 当前帧（已变到 map） |
| 出 | `/tf` | `map → odom → base_link`；`camera_init` 挂 `map`，`imu_link`/`livox_frame` 挂 `base_link` |

## 使用指南

```bash
source /workspace/autonomy/install/setup.bash
cd /workspace/autonomy/src/autonomy
export PATH=/workspace/autonomy/build/autonomy/bin:$PATH
export LD_LIBRARY_PATH="/workspace/autonomy/build/autonomy/lib:/workspace/autonomy/install/autonomy/lib:${LD_LIBRARY_PATH:-}"
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
autolink launch start localization_argus.launch
```

`LD_LIBRARY_PATH` 必须 build 在前：install 里的旧 `libautonomy_localization.so` 会在选 Argus 后端时 `free(): invalid size`。

在仓库根直接 `autolink launch start localization_argus.launch` 会报 `Cannot find launch file`。留在仓库根时传入绝对路径，或 `export AUTOLINK_LAUNCH_PATH=/workspace/autonomy/src/autonomy/autonomy/localization/launch`。

autosim Habitat（仿真与 Argus 分开起）：

```bash
cd /workspace/autonomy
BACKEND=habitat MODE=slam SCENE=17DRP5sb8fy \
  src/autonomy/autosim/scripts/run.py sim

cd /workspace/autonomy/src/autonomy
export AUTOLINK_LAUNCH_PATH=$PWD/autonomy/localization/launch
autolink launch start localization_argus_autosim.launch
```

需要最终轨迹时用前台命令，不要用 `autolink launch stop`：它的停止期限约 3 秒，会截断 Oxford 十几秒起步的 GBA 收尾。

```bash
autonomy.localization --localization_mode=argus \
  --argus_config=autonomy/localization/argus/config/datasets/voxel_slam_oxford.yaml \
  --argus_imu_topic=/imu \
  --argus_lidar_topic=/points
```

## 配置

| 场景 | 配置 |
|------|------|
| Oxford Spires | `argus/config/datasets/voxel_slam_oxford.yaml` |
| HILTI Site3-01/02/04 | `argus/config/datasets/voxel_slam_hilti.yaml` |
| HILTI Site3-03 | `argus/config/datasets/voxel_slam_hilti_site3_03.yaml` |
| HILTI Site1-04 | `argus/config/datasets/voxel_slam_hilti_site1.yaml` |
| autosim | `argus/config/voxel_slam_autosim.yaml` |

`pipeline: voxel_slam` 下只有 `voxel/*` 与 `initialization/min_imu_samples`、`initialization/gravity_magnitude` 生效；`local_mapping/window_size` 与 `initialization/max_accel_variance` 不被 voxel 路径读取。

## 参数

`voxel_slam_default.yaml` 的键全在 `voxel:` 与 `initialization:` 两节下：

| 键 | 默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `initialization/min_imu_samples` | 20 | 静止初始化所需样本数 | 太少时重力方向估歪，整条轨迹倾斜 |
| `initialization/gravity_magnitude` | 9.81 | 重力模长先验 | 与当地不符会让尺度系统性偏 |
| `voxel/voxel_size` | 1.0 | 地图体素边长，米 | 室内用 1.0 会糊掉细节；室外用 0.2 内存暴涨 |
| `voxel/down_size` | 0.5 | 输入点云降采样格 | 过大会丢平面结构，配准退化 |
| `voxel/win_size` | 10 | 滑窗帧数 | 太小约束不足，太大跟不上运动 |
| `voxel/thread_num` | 4 | 并行线程 | 超过物理核数只会互相抢 |
| `voxel/points_have_timestamps` | true | 点是否带逐点相对时间 | 输入没时间戳却留 true，会做出错误的去畸变 |
| `voxel/icp_eigval` | 0.01 | ICP 特征值阈值 | 调大收敛快但易卡在退化方向 |
| `voxel/min_eigen_value` | 0.01 | 平面判定的最小特征值 | 与上一项混淆会让平面提取时好时坏 |
| `voxel/enable_loop` | true | 回环检测 | 室内短序列开着只是白算 |
| `voxel/enable_gba` | true | 全局 BA | 同上；且会让收尾变长 |
| `voxel/enable_local_ba` | true | 局部 BA | 关掉后局部漂移不再被拉回 |
| `voxel/enable_gravity_ba` | false | 重力约束的 BA | 打开后对重力先验敏感 |
| `voxel/gba_voxel_size` | 1.0 | GBA 阶段体素 | 与主图不一致会让回环后地图重影 |
| `voxel/gba_local_win` / `gba_merge_size` | 10 / 5 | GBA 窗口与合并粒度 | 越小越慢、越大越粗 |
| `voxel/gba_maximum_iteration_count` | 1 | 每轮 GBA 迭代 | 调大会显著拉长收尾 |

`trajectory_path` 是落盘路径（默认 `trajectory.tum`），`voxel/save_path` 与 `previous_map` 留空时
不落盘、不做多会话热启动。

:::{note}
**三个 voxel_slam 配置当前都是 0 字节。** `voxel_slam_frontend_only.yaml`、`voxel_slam_icp_lm.yaml`、`voxel_slam_multisession.yaml`
当前都是 0 字节。名字暗示的能力（纯前端、ICP-LM、多会话）在配置层并不存在，要实现得先填文件。
:::


### 预积分与优化

| 键 | 默认 | 作用 | 调错的后果 |
|---|---|---|---|
| `voxel/imu_coef` | 1e-4 | IMU 因子在局部 BA 里的权重 | 调大更信 IMU：运动突变时更平滑，但更吃偏置误差 |
| `voxel/bias_gyro_random_walk` | 1e-4，每秒 | 陀螺零偏的随机游走方差 | 调小把零偏锁死，长航时先慢后快地漂 |
| `voxel/bias_accel_random_walk` | 1e-4，每秒 | 加计零偏的随机游走方差 | 同上，作用在加速度通道 |
| `voxel/minimum_bundle_adjustment_points` | 20 | 触发局部 BA 的最少点数 | 调大后小场景迟迟不优化，调小则每帧都算 |
| `voxel/degrade_bound` | 50 | 连续退化帧的判定上限 | 调小更容易判发散，调大可能带着错位继续跑 |

Oxford 与 HILTI 默认开启回环、全局 BA 与局部 BA；autosim 默认关闭。顶层 GBA 轮数按序列长度自适应：不足 4500 帧两轮，达到 4500 帧四轮，没有配置项。

## 和 Atlas 怎么选

两者都能做 LIO，同一机器人上**只起一个**定位后端。Argus 使用 Voxel-SLAM（体素地图、回环与全局 BA），通道为 `/argus/*`；Atlas 使用其 yaml mission 与 `/atlas/*` 通道。按现有数据与验收链路选型即可。

## 失败模式

| 现象 | 先查 |
|------|------|
| `free(): invalid size` | `LD_LIBRARY_PATH` 是否 build 在前 |
| `Cannot find launch file` | cwd 或 `AUTOLINK_LAUNCH_PATH` |
| 收尾被截断、没有 `GBA finish` | 是否用了 `autolink launch stop` |
| 退出码非零、无最终轨迹 | 初始化、GBA 或写盘失败 |
| 轨迹只有几十个点 | 用了 `/argus/trajectory` 订阅缓存，改用落盘文件 |
| 无里程计 | IMU / 点云通道、外参与时间同步 |
| TF 与 planning 不一致 | `map` / `base_link` 全栈 conf |

## 源码位置

`autonomy/localization/argus/` · `argus_node.*` · `launch/localization_argus*.launch` · `argus/config/`

## 小结

Argus 是纯 LIO：`/imu` 加 `/points` 进 Voxel-SLAM，图像不参与估计。三个操作要点决定成败——
`LD_LIBRARY_PATH` 让 build 目录排在 install 前面（否则选后端时 `free(): invalid size`）、
launch 必须能找到文件（cwd 或 `AUTOLINK_LAUNCH_PATH`）、要最终轨迹就别用 `launch stop`
（3 秒停止期限会截断十几秒起步的 GBA 收尾）。

## 延伸阅读

- 与视觉后端怎么选：[Atlas 视觉 / VIO SLAM](08_atlas/guide.md)
- 激光后端的另一条路：[Cartographer 激光 SLAM](07_cartographer/guide.md)
- 三者的共同数学：[数学原理](03_math.md)

接下来读：[里程计融合（平面 EKF）](09_odometry_fusion.md)。
