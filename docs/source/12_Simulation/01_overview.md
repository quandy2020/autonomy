# 仿真概览

`autosim` 是多后端的**传感器–执行器桥**：把仿真世界里的传感数据发到 autolink，订阅 `/cmd_vel`
推进机器人，并同步 TF 与时钟。它不实现定位、导航与地图 RPC——这些仍由 `autonomy` 负责。

![三个后端与同一条桥：上半是唯一回路，下半是各后端的能力位](images/fig_autosim_bridge.png)

上半部分是唯一的回路：传感出、指令进。下半部分三张卡片是三个后端的真实能力位，取自
`autosim/autosim/backends/capabilities.py`，后端只声明能力，调用方不按后端名字分支。

## 数学原理

仿真按固定控制周期推进，$T=1/\text{control\_hz}$，缺省 `control_hz=50` 即 20 ms 一拍。按时醒来时
用名义周期；后台渲染或推理拖慢时，用真实经过时间补偿：

$$
dt_{\text{eff}}=\min\bigl(t_{\text{now}}-t_{\text{last}},\ 0.25\ \text{s}\bigr)
$$

上限 0.25 秒是为了避免一次长卡顿后机器人「瞬移」过大距离；代价是卡顿期间的仿真慢于真实时间，
所以仿真的实时性要看实际统计，而不是假定 $dt=T$。

机器人本体的推进用独轮车模型的精确圆弧解（见[机器人舞台](08_vehicle_stage.md)），本页只强调时间：
同一段 $dt$ 既用于积分也用于 TF 与里程计，三者不会各走一套时钟。

## 数据流与接口

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6}}}%%
flowchart TD
  W["仿真世界"] -->|渲染 / 物理| S["传感器帧"]
  S --> CH["Autolink 通道"]
  CH --> P["定位 / 感知 / 规划"]
  P --> C["控制"]
  C -->|/cmd_vel| W
  W -->|同步发布 TF 与时钟| T["TF 与时钟"]
```

| 方向 | 内容 | 说明 |
|---|---|---|
| 出 | 激光、图像、深度、IMU、里程计 | 通道名与真机一致，下游不区分来源 |
| 进 | `/cmd_vel` | 唯一执行入口，差速或关节按机型 |
| 出 | TF 与时钟 | `slam` 模式由定位持有 `map→odom` |

桥只做传感器与执行器，不实现定位、导航或地图 RPC；这些仍由 `autonomy` 各域负责。

## 三个后端

| 后端 | 场景来源 | 特点 | 启动依赖 |
|---|---|---|---|
| `habitat`（默认） | HM3D 场景名、`empty`、`.glb` 路径 | 渲染质量高，导航网格约束 | Habitat-Sim |
| `fake` | 程序化世界，无渲染 | 秒级起停，适合流水线回归 | 无 |
| `isaac` | IsaacLab 的 USD 资产 | 刚体物理与接触 | `ISAACLAB_PATH` |

`backends/` 下的 `gzsim/` 与 `holoocean ` 目录只有 README，没有注册，`--backend` 传进去会报
「must be one of: fake, habitat, isaac」。

## 两种模式

| 模式 | 谁管 `map→odom` | 额外输出 | 用途 |
|---|---|---|---|
| `slam`（默认） | 定位模块 | 无 | 验证定位与建图 |
| `nav` | 仿真直接给真值 | 真值 `/map` | 只想验证规划与控制 |

`nav` 模式把定位从链路上摘掉：地图与位姿都是真值，规划器的失败一定来自规划或控制，不是定位
漂移。这是排查导航问题最省时间的一种跑法。

## 参数

`scripts/run.py` 是包装脚本，参数与 `python -m autosim` 一致：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `-b` / `--backend` | choices，未给时 `habitat` | 选基座配置 `config/{backend}.yaml` | 写 `isaac` 但没装 Isaac 时启动即失败 |
| `-c` / `--config` | FilePath，未给时 `config/{backend}.yaml` | 直接指定基座 YAML | 给了它之后 `-b` 被忽略，容易误以为换了后端 |
| `-m` / `--mode` | choices `nav`/`slam`，未给时取配置里的 `slam` | `nav` 发真值地图，`slam` 由定位持有 `map→odom` | 选错会与定位抢 `map→odom`，表现为位姿跳变 |
| `-s` / `--scene` | str，未给时取配置里的 `kEZ7cmS4wCh` | 场景名、场景 YAML 或 `.glb` 路径 | 名字不存在时启动报找不到资源 |
| `-r` / `--robot` | str，未给时取配置里的 `turtlebot3` | 机器人名或机器人 YAML 路径 | 与场景尺度不符时机器会陷进地面或悬空 |
| `-p` / `--people` | str，未给时取配置里的关闭 | `0`/`1` 开关，不是人数；人数在场景配置里 | 当成人数填 5 会被解析拒绝 |
| `-l` / `--list` | flag | 列出可用后端、模式、场景与机器人后退出 | 无副作用 |
| `--check-config` | flag | 校验合成后的配置与每个引用资源，不启引擎 | 资源缺失只有到这里才会暴露 |
| `--print-config` | flag | 打印合成后的配置 YAML 后退出 | 想知道最终生效值就先跑它 |

同名环境变量 `BACKEND` / `MODE` / `SCENE` / `ROBOT` / `PEOPLE` 可以替代命令行。

## 机器人

| 名称 | 形态 | 配置文件 |
|---|---|---|
| `turtlebot3_burger` | 差速 | `config/robots/turtlebot3_burger.yaml` |
| `husky` | 差速（大） | `config/robots/husky.yaml` |
| `google_robot` | 移动操作 | `config/robots/google_robot.yaml` |
| `unitree_go2` | 四足 | `config/robots/unitree_go2.yaml` |
| `unitree_g1` | 人形 | `config/robots/unitree_g1.yaml` |

每个 profile 同时给出 URDF 与 USD 路径，切换后端不用重新建模。包装脚本把 `turtlebot3` 映射到
`turtlebot3_burger`；直接用 `python -m autosim` 时要写完整 profile 名。

## 传感器

传感器不在命令行里配。改 `config/{backend}.yaml` 或 `config/robots/<profile>.yaml` 的
`habitat.sensors.*`，仿真按配置生成通道，再由 autolink 发出。要加一路相机，改配置并确认
下游订阅的名字一致即可。

## 单实例

仿真默认只允许一个实例：锁文件 `/tmp/autosim.lock`，可用 `AUTOSIM_INSTANCE_LOCK_PATH` 改写。
第二个实例启动会直接失败，而不是悄悄抢通道。并行跑多用例时，每个实例要给不同的锁路径与
通道命名空间。

## 使用指南

先看有哪些可选项，再启动；停止用独立脚本，避免直接 kill 进程留下实例锁。

```bash
autosim --list
autosim -b fake                       # 最快的一条闭环
autosim -b habitat -m nav -s empty -r turtlebot3
python3 scripts/stop.py               # 停当前实例
```

`-b fake` 能在无渲染环境跑通整条链路，适合先确认通道名与话题；换到 `habitat` 只改后端。


| 脚本 | 作用 |
|---|---|
| `scripts/run.py` | 启动仿真 |
| `scripts/teleop.py` | 键盘遥控（另开终端） |
| `scripts/stop.py` | 停止当前实例 |

## 与真机的差异

| 项 | 仿真 | 真机 |
|---|---|---|
| 传感器噪声 | 可配置，通常更干净 | 真实噪声与遮挡 |
| 延迟 | 固定且已知 | 波动且难测 |
| 场景 | 静态或脚本化 | 动态且不可控 |

第一项的差异会让算法在仿真里「太顺」：噪声下的鲁棒性必须在真机验证。

## 失效条件

| 条件 | 现象 |
|---|---|
| 机器上已有实例 | 第二个实例被锁挡住，日志提示锁路径 |
| `ISAACLAB_PATH` 未设置 | `isaac` 后端导入失败 |
| `-p 1` 但未下载行人资产 | 启动时缺资产，按提示先跑下载脚本 |
| 场景名拼错 | 后端加载失败，`--list` 可查可用场景 |

## 小结

`autosim` 只做翻译，因此三个后端可以共享同一套上层；`nav` 模式移除定位变量，`slam` 模式
保留完整链路。选后端的标准是「要不要渲染与物理」，不是「哪个更真」。

## 延伸阅读

- 场景与资产： [仿真场景](04_usage.md)
- 配置字段： [仿真配置](04_usage.md)
- 真机部署： [部署章节](../02_Installation/00_guide.md)

接下来读：[快速开始](02_quickstart.md)。
