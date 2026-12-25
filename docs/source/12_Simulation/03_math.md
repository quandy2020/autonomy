# 仿真中的数学

仿真把「速度指令」变成下一时刻的位姿，再把位姿变成传感器看到的几何；两者之间还夹着时间步
与噪声。下面的公式对应后端实现，参数变化后的偏差可直接据此估算。

## 积分与步长

### 积分

本仓库的仿真**不是**欧拉折线，而是精确圆弧。`autosim/autosim/robot/plant.py` 的
`integrate_unicycle` 在 $|\omega| \ge 10^{-9}$ 时按 ICR 闭式解推进：

$$
R = \frac{v}{\omega}, \qquad
x_{k+1} = x_k + R\,(\sin\theta_{k+1} - \sin\theta_k), \qquad
y_{k+1} = y_k - R\,(\cos\theta_{k+1} - \cos\theta_k), \qquad
\theta_{k+1} = \theta_k + \omega\,\Delta t
$$

只有当 $\omega$ 接近 0 时才退化成直线公式（欧拉形式），此时圆弧半径趋于无穷，两者本就等价。
所以「步长把圆弧切成折线、转弯半径看起来偏大」在本实现里不成立：一步就是准确圆弧。

### 步长真正影响什么

与步长有关的不是圆弧离散，而是「一个 step 内速度恒定」这个假设。代码先用
`slew_rate` 把速度按加速度上限往命令值爬，再用首末平均
`v_avg = 0.5·(v0 + v1)` 代替 step 内的斜线——等效于假设速度在中点阶跃。

| 越界条件 | 后果 |
|---|---|
| step 长、加速度上限紧、初末速度差大 | 平均近似误差变大，仿真比真机「走得更直」 |
| 把 `max_linear_accel` / `max_angular_accel` 设成 ≤ 0 | 关掉爬坡，速度瞬间到位 |
| 只用更小的 step | 误差下降，但墙钟时间随之下降 |

判据：当 $|v_1 - v_0| / a_{\max}$ 接近或超过 step 时，平均近似的误差已经不能忽略。

## 传感器几何与噪声

### 传感器几何

![指令到位姿的四个真实环节](images/fig_sim_integration.png)

四步按顺序执行：看门狗清零命令、按加速度上限爬坡、首末平均、精确圆弧推进。左下是里程计噪声
的随机游走公式，右下是两处容易写错的语义（步长影响什么、看门狗让谁失效）。


激光扫描的每个点由距离与角度决定：

$$
p_i = \left(x + r_i \cos(\theta + \phi_i), \; y + r_i \sin(\theta + \phi_i)\right)
$$

$\phi_i$ 是扫描内第 $i$ 束的角度。角度分辨率的设置会直接影响定位精度：分辨率越粗，
匹配时可用约束越少。

### 深度到点云

仿真提供的深度图与真实相机一样需要反投影：

$$
X = \frac{(u - c_x) Z}{f_x}, \qquad Y = \frac{(v - c_y) Z}{f_y}
$$

内参与真机不一致时，仿真里看起来正常的点云到真机会整体伸缩。

### 噪声模型

| 噪声 | 典型做法 | 影响 |
|---|---|---|
| 测距噪声 | 高斯加偏置 | 影响匹配收敛 |
| 角度噪声 | 均匀分布 | 影响远距离点 |
| 里程计漂移 | 速度相关 | 影响定位长时稳定 |

第一项若设为理想值，仿真里的定位会显著优于真机，导致参数过拟合。

## 数据流与接口

仿真数学只服务一件事：让传感器数据与真值在同一个时钟、同一个坐标系下自洽。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  A["真值状态"] --> B["积分推进"]
  B --> P["位姿"]
  P --> G["传感器几何：安装外参"]
  G --> O["观测"]
  O --> N["噪声模型"]
  N --> C["输出到通道"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class G entry
  class B,N process
  class A,P,O,C data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

| 输入 | 内容 | 说明 |
|---|---|---|
| 控制指令 | 线速度、角速度 | 每拍常数 |
| 步长 | 名义 $1/\text{control\_hz}$ 或实测经过时间 | 两者之差决定仿真快慢 |
| 安装外参 | 传感器相对基座 | 错一个量级就是「点云整体偏移」 |

| 输出 | 内容 | 说明 |
|---|---|---|
| 真值位姿 | 连续、无噪声 | 评估 ATE 的基准 |
| 带噪观测 | 按噪声模型扰动 | 只有这一路进算法 |

## 参数

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `control_hz` | float，50 | 控制与积分周期 | 调低后大步长积分误差增大 |
| 步长上限 | float，0.25 s | 单拍最大积分时间 | 去掉后卡顿会造成位姿跳变 |
| 里程计噪声 | float，0.0 | 按路径长度累加的系数 | 调大用于压测，但会掩盖算法自身误差 |
| 深度尺度 | float，0.001 | 16 位深度单位换算 | 填错时点云整体缩放 |

## 使用指南

用固定步长验证积分正确性，再用实测步长验证实时性：

```bash
autosim -b fake -m nav -s empty -r turtlebot3   # 固定步长，排除渲染抖动
autolink channel echo /odom                      # 看位姿是否连续
```

`fake` 后端没有渲染，$dt$ 恒等于名义周期，是验证积分与几何的第一选择。换到 `habitat` 后如果位姿出现
跳变，先看是不是渲染超时让 $dt$ 撞到了 0.25 秒上限。

## 数值示例

以 0.8 米每秒、0.5 弧度每秒、0.02 秒步长为例：

| 量 | 值 |
|---|---|
| 每步位移 | 0.016 米 |
| 每步转角 | 0.01 弧度 |
| 一秒后转角 | 0.5 弧度 |
| 圆弧半径 | 1.6 米 |

半径由速度除以角速度得到，与步长无关。这一条常被用来校验仿真配置是否正确。

复现上表只需一次调用：

```python
# 在 autosim/ 目录下执行，PYTHONPATH=. python3
from autosim.robot.plant import Robot

x, y, yaw = Robot.integrate_unicycle(0.0, 0.0, 0.0, 0.8, 0.5, 0.02)
# x=0.016  y=8e-05  yaw=0.01；与表里的每步位移、转角一致
```

`integrate_unicycle` 是静态方法，不需要构造 `Robot`，也不依赖后端。

### 与欧拉折线的差距

若改用「按上一拍航向直行」的显式欧拉，单步横向偏差的主项是

$$
\Delta y_{\mathrm{euler}}\approx\frac{1}{2}\,v\,\omega\,\Delta t^{2}
$$

以 $v=0.8$ m/s、$\omega=0.5$ rad/s 为例：

| 步长 | 单步横向偏差 | 相对本步位移 |
|---|---|---|
| 0.02 s（50 Hz） | 0.08 mm | 0.5% |
| 0.10 s（10 Hz） | 2 mm | 2.5% |
| 0.25 s（上限） | 12.5 mm | 6.25% |

50 Hz 下单步误差只有 0.08 mm，但连续转弯时误差会按步数累加；步长撞到 0.25 s 上限时，
每步都是厘米级。精确圆弧把这一项从「每步都欠一个转角」变成「只有速度在一个 step 内变化」
带来的二阶误差。


## 失效条件

| 条件 | 现象 |
|---|---|
| 步长过大且加速度上限紧 | 平均近似误差变大，与真机出现偏差 |
| 角分辨率过粗 | 定位抖动 |
| 内参与真机不符 | 点云伸缩 |
| 无噪声 | 参数过拟合 |

## 小结

仿真的数学只有两步：速度积分位姿、位姿生成观测。积分用的是精确圆弧，所以「转弯半径随步长偏大」
这个常见判断在这里不成立；真正与步长挂钩的是「一个 step 内速度恒定」这个假设。步长、角分辨率、
内参、噪声四项决定仿真与真机的接近程度。

## 延伸阅读

- 参数配置：[使用指南](04_usage.md)
- 后端差异：[概览](01_overview.md)
- 车辆模型： [车辆抽象](08_vehicle_stage.md)
