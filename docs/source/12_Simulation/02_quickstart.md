# 快速开始

目标：用最快的后端把一条感知到控制的链路跑通，再决定是否升级到场景或外部引擎。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| `autosim` 的 Python 依赖可用 | 它既有 C++ 也有 Python 组件，缺依赖时先报导入错误 |
| 场景资源路径可访问 | 缺场景时 Habitat 起不来，错误多半只说资源找不到 |
| 先跑 `fake` 后端确认链路 | 它不依赖渲染，能把「配置错」与「引擎错」分开 |

## 步骤

![两个入口与九个参数](images/fig_autosim_cli.png)

`python3 -m autosim` 直接进 `Runner`，参数最全；`autosim/scripts/run.py` 是包装脚本，额外把
`turtlebot3`、`tb3`、`burger`、`go2`、`g1` 这些别名换成完整 profile 名，其余参数原样交给
`Runner`。左边九行是直接入口的真实参数，其中 `--people` 是 0/1 开关而不是人数；`--list`、
`--check-config` 与 `--print-config` 是不起仿真就能查目录或验证配置的三个开关。

```bash
export PATH="$PWD/build/release/bin:$PATH"
python3 -m autosim --config autosim/config/fake.yaml
autolink launch start autonomy/system/launch/sim_fullstack.launch
```

第一条启动仿真（假后端），第二条启动整栈。顺序不能反：整栈启动时定位需要立刻拿到传感器
数据，否则会在初始化阶段失败。

## 切换到场景或外部引擎

`fake` 跑通后，换后端只改 `--backend` 或 `--config`，上层启动命令不变：

```bash
python3 -m autosim --config autosim/config/habitat.yaml     # 照片级室内场景
python3 -m autosim --config autosim/config/mujoco.yaml      # MJCF 物理 + mj_ray / 离屏 RGB-D
python3 -m autosim --config autosim/config/gzsim.yaml       # Gazebo Sim SDF 世界
```

`mujoco` 需要先装 Python 包（`pip install -e "autosim[mujoco]"`）；`gzsim` 需要系统里有
`ign gazebo`（Gazebo Sim Fortress）；`isaac` 需要 `ISAACLAB_PATH` 与 USD 资产。升级到这些
后端前，先跑 `--check-config` 能一次确认依赖与资产是否齐全。

## 假后端为什么先跑

| 优点 | 说明 |
|---|---|
| 无渲染 | 不需要 GPU 与图形栈 |
| 启动快 | 秒级 |
| 场景固定 | 便于回归对比 |

它验证的是「通道与坐标系」，不是「视觉效果」。

## 期望输出

| 检查 | 命令 | 判据 |
|---|---|---|
| 仿真在跑 | 进程列表 | 进程存在 |
| 有数据 | `autolink channel hz <扫描通道>` | 频率与配置一致 |
| 有位姿 | `autolink channel echo <位姿通道>` | 数值随移动变化 |
| 能控制 | 下发速度 | 位姿按指令变化 |

第四条是闭环验证：只有「指令到动作」通了，链路才算完整。

## 两个关键量

| 量 | 默认 | 说明 |
|---|---|---|
| 控制频率 | 50 Hz | 仿真推进速度 |
| 看门狗 | 0.5 秒 | 超时判定通信中断 |

两者必须匹配：控制频率掉到 2 Hz 以下，看门狗会判定超时并停车。这是仿真里最常见的
「莫名其妙停车」原因。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 启动报缺资源 | 场景文件路径错 | 核对配置里的资源根 |
| 无传感器数据 | 后端能力未声明 | 检查能力配置 |
| 位姿不动 | 速度通道无人消费 | 确认仿真订阅了指令 |
| 间歇停车 | 看门狗超时 | 提高控制频率或放宽看门狗 |
| Isaac 启动很慢 | 首次加载 USD 资产 | 预热或改用 Habitat |
| 报缺 `mujoco` 模块 | 没装 MuJoCo extra | 执行 `pip install -e "autosim[mujoco]"` |
| `gzsim` 报找不到 `ign` | 没装 Gazebo Sim 或不在 PATH | 安装 ignition-fortress 并检查 PATH |
| `isaac` 报缺 USD | 选了无 USD 的 profile | 换 `turtlebot3_burger` 或 `husky` |

## 小结

快速开始的关键是「先假后真」：用假后端验证通道与坐标系，再按目标换到场景或外部引擎。
两个关键参数（控制频率、看门狗）必须匹配。

## 延伸阅读

- 后端选择：[概览](01_overview.md)
- 参数细节：[使用指南](04_usage.md)
- 外部引擎：[Gazebo Sim 与 MuJoCo 后端](07_gzsim_mujoco.md)
- autosim 结构：[autosim](06_autosim.md)

接下来读：[仿真中的数学](03_math.md)。
