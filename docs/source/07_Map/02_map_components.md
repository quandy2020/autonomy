# 地图组件总览

地图域拆成一组可单独启用的组件，每个组件有明确的输入、输出与成本。按「需要什么」选组件，
比整域全开更省资源。

## 组件清单

![六个组件的装配顺序与三条装配常识](images/fig_map_components.png)

左边六级台阶按「越往后越贵」排列，位置越靠下代表越少用；右边三块是装配时最容易搞错的常识：
`map` 是库不是进程、层顺序固定、膨胀的开销随分辨率按面积增长。底栏说明依赖是硬性的——缺 PCL 或
TBB 时 configure 直接 FATAL，不存在自动降级。

| 组件 | 输入 | 输出 | 是否必备 |
|---|---|---|---|
| 占据栅格 | 地图文件 | 二维占据概率 | 必备 |
| 代价地图 | 栅格、传感器 | 分层代价 | 必备 |
| 膨胀层 | 障碍层 | 距离衰减代价 | 常用 |
| 多层高程 | 点云或深度 | 高程与坡度 | 按场景 |
| 距离场 | 障碍集合 | 最近距离与梯度 | 按场景 |
| 语义层 | 标注或任务 | 区域属性 | 按场景 |

前四行覆盖绝大多数平地导航；后两行用于越野、机械臂与规则约束。

## 数学原理

代价地图不是「障碍填 254、其余填 0」的二值图。障碍层只负责标出致命格，膨胀层再把「离障碍多远」
转成一个按距离衰减的代价，规划器据此偏好远离墙的路线。整个转换是三步：

1. **找距离。** 对每个自由格，求到最近的致命格的距离 $d$（单位：格）。这一步是距离变换，
   只依赖障碍集合，与机器人大小无关。
2. **按半径分层。** 把 $d$ 乘分辨率换成米，与内切半径 $r_{\text{in}}$、膨胀半径 $r_{\text{inf}}$ 比较。
3. **指数衰减。** 在 $r_{\text{in}}$ 之外按指数形式衰减，到 $r_{\text{inf}}$ 附近已接近 0。

写成式子就是 `InflationLayer::computeCost` 的三段：

$$
\text{cost}(d)=\begin{cases}
254 & d=0 \\[2pt]
253 & 0<d\,\Delta \le r_{\text{in}} \\[2pt]
\left\lfloor 252\exp\big(-k\,(d\,\Delta-r_{\text{in}})\big)\right\rfloor & d\,\Delta>r_{\text{in}}
\end{cases}
$$

$\Delta$ 是分辨率，$k$ 是 `cost_scaling_factor`。指数段的系数是 252 而不是 253：源码写的是
`(INSCRIBED_INFLATED_OBSTACLE - 1) * factor`，也就是 $253-1$。253 的意思是「内切碰撞」，车心落在
这一圈里车身一定压到障碍；254 只有障碍格本身才是。

**数值示例。** 取本仓库的缺省值 $\Delta=0.05$ m、$k=12$、$r_{\text{in}}=0.115$ m（角点 0.105 加 0.01 m 默认 padding），
离障碍不同距离处的代价：

| 距离 | 落在哪一段 | 代价 |
|---|---|---|
| 0 | 致命 | 254 |
| 0.10 m | 内切圈内 | 253 |
| 0.15 m | 指数段 | $\lfloor 252e^{-0.42}\rfloor=165$ |
| 0.20 m | 指数段 | $\lfloor 252e^{-1.02}\rfloor=90$ |
| 0.25 m | 指数段（膨胀半径处） | $\lfloor 252e^{-1.62}\rfloor=49$ |
| 0.30 m | 圈外 | 0（该格不参与膨胀） |

两件事从这张表读出来。其一，膨胀半径处的代价仍有 49，再往外一格直接归零——`updateBounds` 只把
更新范围向外扩 `inflation_radius`，圈外的格子根本不参与计算，不是「算出来接近 0」。规划器在 0.25 m
处感到中等惩罚，0.30 m 处则完全没有。其二，$k$ 决定衰减快慢：把 12 改成 3，0.25 m 处代价从 49 升到
$\lfloor 252e^{-0.405}\rfloor=168$，规划器会更强烈地远离墙。

**内切半径从哪来。** 它由足迹决定：方形的内切半径是半边长，圆形机器人就是半径。本仓库的足迹是
以 0.105 为角的方形，加 0.01 m padding 后内切半径 0.115 m、外接半径 $0.115\sqrt2\approx0.163$ m。膨胀半径 0.25 比外接半径
还大 0.087 m，这一段是留给控制误差与定位抖动的余量。

## 数据流与接口

六个组件里有四个有对应的线上类型，两个只在进程内使用：

| 组件 | 线上类型 | 来源 | 说明 |
|---|---|---|---|
| 占据栅格 | `map_msgs::OccupancyGrid` | 地图文件或建图进程 | `data` 是行优先一维数组，`-1` 为未知 |
| 代价地图 | `nav_msgs::Costmap` | 代价地图进程 | 几何在 `metadata`，代价值在 `data` |
| 多层高程 | `map_msgs::GridMap` | 点云或深度 | `layers` 与 `data` 按下标对齐 |
| 语义层 | `map_msgs::GridMap` 的一层 | 标注或任务 | 同样按层名索引 |
| 膨胀层 | 无独立类型 | 进程内 | 作为代价地图的一层存在 |
| 距离场 | 无独立类型 | 进程内 | `EsdfMap` 是库类，不发布消息 |

最后两行是选型时容易漏的一点：想在别的进程里用膨胀结果，得通过代价地图那一层，而不是去找一个
「膨胀消息」。

## 选择流程

基础层的选择只问两个问题：是否只在平地跑、是否有高度信息。

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  S(["选基础层"]) --> Q1(["只在平地跑？"])
  Q1 -->|是| A["占据栅格 + 代价地图 + 膨胀"]
  Q1 -->|否| Q2(["有坡道或高度信息？"])
  Q2 -->|是| B["基础层 + 多层高程栅格"]
  Q2 -->|否| A

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class S,B process
  class A data
  class Q1,Q2 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

可选层按需叠加，两类需求可以同时存在：

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  BASE(["基础层已定"]) --> Q3(["需要禁行、限速等区域规则？"])
  Q3 -->|是| C["追加语义层"]
  Q3 -->|否| Q4(["需要快速距离查询？"])
  C --> Q4
  Q4 -->|是| D["追加距离场"]
  Q4 -->|否| E["选型完成"]
  D --> E

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class BASE,C,D process
  class E data
  class Q3,Q4 decision
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

四步顺序即成本顺序：越往后越贵，越少用。

## 各组件的成本

| 组件 | 内存 | CPU | 更新频率 |
|---|---|---|---|
| 占据栅格 | 中 | 低 | 一次 |
| 代价地图 | 中 | 中 | 与传感器同频 |
| 膨胀层 | 中 | 中高 | 与障碍同频 |
| 多层高程 | 高 | 高 | 与传感器同频 |
| 距离场 | 中 | 高（初始化） | 障碍变化时 |
| 语义层 | 低 | 低 | 低频 |

第三行是常被低估的开销：膨胀是对每个障碍做距离传播，分辨率越高代价越大。

## 组件之间的依赖

| 组件 | 依赖 | 缺失后果 |
|---|---|---|
| 代价地图 | 占据栅格或障碍源 | 无初始代价 |
| 膨胀层 | 障碍层 | 无距离衰减 |
| 距离场 | 障碍集合 | 无法构建 |
| 语义层 | 无 | 独立生效 |

依赖是数据依赖，不是启动顺序：代价地图可以先建，等障碍层有数据后再更新。

## 组合示例

| 场景 | 组件组合 |
|---|---|
| 室内平地导航 | 栅格 + 代价地图 + 膨胀 |
| 仓储窄通道 | 同上，加语义层做单行限速 |
| 园区坡道 | 加多层高程 |
| 机械臂避障 | 距离场为主，栅格为辅 |

第三行与第四行代表两类不同需求：前者需要「地面形状」，后者需要「到最近障碍的距离」。

最小可用组合就是三层。下面是整机预设的摘录，层级由 `plugins` 顺序决定：

```text
# autonomy/system/conf/autonomy.pb.txt（摘录）
costmap {
  resolution: 0.05
  width: 20
  height: 20
  frame_id: "map"
  plugins: "static_layer"
  plugins: "obstacle_layer"
  plugins: "inflation_layer"

  static_layer {
    map_topic: "/map"
    lethal_cost_threshold: 65
    trinary_costmap: true
  }
  obstacle_layer {
    sensor_sources { key: "scan" value { topic: "/scan" data_type: "LaserScan" } }
  }
  inflation_layer {
    inflation_radius: 0.25
    cost_scaling_factor: 12
  }
}
```

要加降噪，在 `plugins` 里插入 `plugins: "denoise_layer"`，再补一个 `denoise_layer { denoise_radius: 2 }`。
只写配置块、不写 `plugins` 那一行，层不会加载。

## 参数

代价地图的几何在 `costmap` 块，各层在自己的子块里。缺省值取自 `system/conf/autonomy.pb.txt`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `resolution` | double，0.05 m | 栅格边长 | 调小更精细、内存按平方增长；调大则薄墙会被跳过 |
| `width` / `height` | int32，20 / 20 m | 局部窗口尺寸 | 太小则路径一出窗口就判未知 |
| `frame_id` | string，`map` | 代价地图坐标系 | 与定位输出不一致时整图错位 |
| `robot_radius` | double，0.105 m | 圆形近似半径 | 小于真实半径会贴着障碍走 |
| `footprint.points` | repeated Point2D，四个 0.105 角点 | 方形足迹 | 与真实外形不符时内切半径算错 |
| `static_layer.trinary_costmap` | bool，true | 静态图只保留三值 | 关掉后灰度中间值会混进代价 |
| `static_layer.transform_tolerance` | double，0.1 s | 查 TF 的容忍时长 | 调小在 TF 抖动时频繁丢帧 |
| `static_layer.footprint_clearing_enabled` | bool，false | 是否清掉足迹内的障碍 | 打开会把贴身的真实障碍抹掉 |
| `inflation_layer.cost_scaling_factor` | double，12 | 指数衰减系数 $k$ | 调小更远离墙；调大几乎贴着墙走 |
| `inflation_layer.inflation_radius` | double，0.25 m | 衰减参考距离 | 小于外接半径时等于没有安全余量 |
| `inflation_layer.inflate_unknown` | bool，false | 是否把未知当障碍膨胀 | 打开后未探索区域会形成一圈禁行 |
| `inflation_layer.inflate_around_unknown` | bool，false | 是否在未知边界也膨胀 | 同上，作用于边界而非内部 |

### 同一个机器人，五处半径

`robot_radius` 出现在多个模块的配置里，但它只在 footprint 少于三个点时兜底：有 footprint 时，
碰撞与内切半径都按 footprint 算（`costmap_2d_wrapper.cpp` 的 `use_radius_` 分支），并且默认再加
`footprint_padding` 的 0.01 m。所以要把每个文件的 footprint 一并列出：

| 模块 | 位置 | `robot_radius` | 同文件 footprint |
|---|---|---|---|
| 规划（整机） | `autonomy.pb.txt` 的规划 costmap | 0.105 | 方形，角点 ±0.105 |
| 规划（模块独立） | `planner.pb.txt` | 0.2 | 矩形，±0.18 × ±0.14 |
| 控制 | `autonomy.pb.txt` 的控制 costmap | 0.105 | 方形，角点 ±0.105 |
| MPPI 判据 | `grid_obstacles_critic.robot_radius_m` | 0.11 | 无 |
| 覆盖作业 | `task/navigation/coverage/conf/coverage_controller.pb.txt` | 0.18 | 无 |
| 回充 | `task/conf/charging.pb.txt` | 0.22 | 无 |
| 探索 | `system/conf/exploration.pb.txt` | 0.22 | 矩形，±0.18 × ±0.14 |

仓库里有两套车体几何：0.21 m 见方（`autonomy.pb.txt`，加 padding 后外接 0.163 m），和
0.36 × 0.28 m 矩形（`planner.pb.txt` 与 `exploration.pb.txt`，加 padding 后 0.38 × 0.30 m，
外接 0.242 m、内切 0.15 m）。

带 footprint 的四处，`robot_radius` 只是兜底值，真正参与碰撞的是 footprint；不带 footprint 的覆盖与
回充，才是把车当成半径 0.18 / 0.22 的圆。0.18 能包住 0.21 m 车的 0.163 m 外接圆，包不住 0.36 m 车的
0.242 m：覆盖作业若跑在大车上，四个角会允许压进障碍。回充的 0.22 距 0.242 m 还差 22 mm，同样偏小。
这两个文件都没有写适用机型，换车前按 footprint 重算一次。

## 使用指南

装一套地图栈的顺序与验证方式：

| 步 | 做什么 | 怎么确认做对了 |
|---|---|---|
| 1 | 先只加载占据栅格 | 能查到唯一的栅格通道，`data` 长度等于宽乘高 |
| 2 | 加代价地图并配上几何 | 代价地图的 `metadata` 分辨率与栅格一致 |
| 3 | 再叠膨胀层 | 障碍附近出现递减代价，远离后回到自由值 |
| 4 | 按场景补高程、距离场或语义层 | 每加一层，先确认层名出现在 `layers` 里 |

第 3 步的验证只需要看代价是否随距离单调下降；如果整片区域同值，多半是膨胀半径或缩放系数没生效。

确认两层都在发布，并看频率：

```bash
autolink channel info /map
autolink channel info /global_costmap
autolink channel hz /global_costmap
```

`info` 看谁在写、队列深度；`hz` 看更新频率是否与配置的 `update_frequency` 一致。

## 验证

| 组件 | 验证方法 | 判据 |
|---|---|---|
| 占据栅格 | 与真实环境对照 | 墙的位置一致 |
| 代价地图 | 观察障碍附近的代价梯度 | 平滑且单调 |
| 膨胀层 | 检查通道是否被完全封堵 | 可通行宽度大于车宽 |
| 多层高程 | 观察坡面连续性 | 无台阶状断裂 |

第三条最实用：膨胀过大时，窄通道会被判为不可通行，表现为「明明能过却绕路」。

## 失败模式

| 现象 | 组件 | 处理 |
|---|---|---|
| 通道被判死 | 膨胀层 | 降低膨胀半径或半径策略 |
| 坡道被当墙 | 多层高程未启用 | 启用并接入控制器 |
| 禁行区不生效 | 语义层未加载 | 检查语义层配置 |
| 距离查询很慢 | 距离场未预热 | 启动时构建 |

## 小结

组件选择沿着「平坦到复杂、便宜到昂贵」的顺序展开。四步判断足以覆盖常见场景，成本差异
主要来自膨胀与多层栅格两项。

## 延伸阅读

- 代价地图细节：[代价地图](03_costmap2d.md)
- 多层栅格细节： [多层栅格](04_grid_map.md)
- 表示对照：[综述](06_survey.md)
