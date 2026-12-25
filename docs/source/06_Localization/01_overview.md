# 定位概览

定位维护三类状态，3 种后端共享同一个出口：换后端只改 `--localization_mode`，下游订阅不变。

![一个域、三种后端、三样产物](images/fig_localization_overview.png)

上面一排是三样产物，下面三张卡是三种后端：输入不同、内部方法不同，但出口相同。看这张图只需要记住：换后端只改 `--localization_mode`，下游订阅的东西不变。

## 数据流：在系统中的位置

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  S["传感器"] --> L["定位"]
  L --> T["map → odom"]
  T --> P["规划"]
  P --> C["控制"]
  L --> M["地图"]
  M --> P

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class S entry
  class L,P,C process
  class T,M data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

定位是唯一同时输出「坐标变换」与「环境结构」的域。规划既需要位姿，也需要地图，两者
缺失任何一个都无法工作。

## 三类状态

| 状态 | 内容 | 失效后果 |
|---|---|---|
| 位姿 | 机器人在世界中的位置与朝向 | 规划起点错，路径不可用 |
| 地图 | 占据栅格或稀疏地图 | 规划无边界，路径穿越障碍 |
| 变换 | `map → odom` 的修正量 | 下游坐标链断裂 |

三者相互依赖：位姿靠地图匹配，地图靠位姿拼接，变换是两者的差值。任一环失效，另外两个
也会在数秒内失准。

## 三种后端的接口

对外接口一致，内部完全不同：

| 项 | 统一行为 | 差异 |
|---|---|---|
| 入口 | 同一个进程，不同模式参数 | 配置目录与文件名不同 |
| 位姿输出 | 同一类消息 | 频率与平滑程度不同 |
| 地图输出 | 占据栅格或点云 | 类型与分辨率不同 |
| 变换 | 发布 `map → odom` | 更新频率不同 |

统一接口的价值是切换后端不改下游代码，只改启动参数。

## 模式切换

| 模式 | 启动参数 | 说明 |
|---|---|---|
| 建图 | 默认 | 同时估计位姿与地图 |
| 纯定位 | 加载已有状态文件 | 只估计位姿，地图固定 |
| 融合 | 附加里程计与 IMU | 用外部速度信息约束 |

纯定位的关键是状态文件：没有它就没有地图，也就没有初始位姿。融合模式的输入必须与
坐标链一致，否则修正量会把位姿拉偏。

后端由 `--localization_mode` 选，缺省是 `cartographer`。同一个进程加载不同后端，配置目录与文件名随之后端变化——Cartographer 读 `conf/cartographer/*.lua`，`--configuration_basename` 缺省 `backpack_2d.lua`；纯定位用 `backpack_2d_localization.lua`，仿真用 `autosim_2d.lua`。

Atlas 有六种视觉组合，不是一个开关：`monocular` / `stereo` / `rgbd`，各带一个 `_inertial` 版本（`mono`、`vio`、`rgb-d_imu` 等是别名）。选错组合的表现是「能启动但位姿不收敛」，而不是启动失败。

## 精度与代价

| 后端 | 精度来源 | 代价 |
|---|---|---|
| Cartographer | 扫描匹配与回环 | 内存高，长期建图需要分块 |
| Atlas | 视觉特征与重投影 | 纹理依赖强，弱光与白墙易丢 |
| Argus | 点云配准与 IMU 预积分 | 参数敏感，外参标定要求高 |

三者都不便宜：定位是整机里 CPU 与内存占用最高的域之一，裁剪时通常不是首选目标。

## 观测点

| 观测 | 命令 | 判据 |
|---|---|---|
| 位姿频率 | `autolink channel hz <位姿通道>` | 与配置一致 |
| 位姿内容 | `autolink channel echo <位姿通道>` | 静止时数值稳定 |
| 变换 | `autolink node info -a` | 列出的节点里有定位与 TF 发布者 |
| 地图 | 可视化里观察栅格 | 边界闭合并与真实环境一致 |

第三项确认「有没有发」，第四项确认「发得准不准」。两者都通过，定位才算可用。

## 小结

定位维护位姿、地图、变换三类状态，三个后端共享同一套接口。切换后端只改参数，但精度
来源与代价完全不同。

## 延伸阅读

- 跑通默认后端：[快速开始](../14_Commsgs/02_quickstart.md)
- 原理推导：[数学原理](../11_Prediction/03_math.md)
- 后端专题： [Cartographer、Atlas、Argus](00_guide.md)
- 轮速与陀螺如何合成 `odom → base_link`：[里程计融合（平面 EKF）](09_odometry_fusion.md)
