# 覆盖作业规划（Fields2Cover）

覆盖作业要回答一个和「从 A 到 B」不同的问题：把一块多边形田地按作业幅宽铺满，怎么走最短、少重复、
不掉头掉进沟里。实现是 `autonomy/planning/planner/fields2cover/`，四段流水线：内缩地头、找条带方向、
排访问顺序、连转弯。

![四段流水线、默认关闭的编译开关与三处枚举缺口](images/fig_fields2cover.png)

先看上面四格：每格都标了驱动它的配置项与缺省值。再看左下角——这份实现**默认不编译**，
`AUTONOMY_BUILD_FIELDS2COVER` 缺省为 `OFF`；右下角是三个「枚举里只有一个值」的能力缺口，
调不通时先看这两块，比读算法快。

## 问题与适用场景

| 场景 | 结论 | 理由 |
|---|---|---|
| 农田、园区清扫、大面积喷洒 | 适用 | 有明确多边形边界与固定作业幅宽 |
| 不规则地块、带孔洞（树木、水池） | 适用 | `Cell` 支持内环，条带会绕开孔洞 |
| 需要梯形或往复式分块 | 当前不可用 | `DecompAlg` 只有 `NONE` |
| 需要蛇形、螺旋等访问顺序 | 当前不可用（顶层） | `RPAlg` 只有 `SHORTEST_ROUTE`，排序类只能单独调用 |
| 需要全局最优顺序 | 不保证 | 贪心 + 限时 2-opt，非精确求解 |
| 动态障碍、边作业边重规划 | 不在范围内 | 入口不提供障碍更新与取消 |

## 与规划插件的关系

它不是 `PlannerServer` 的插件。`PlannerServer` 注册的是 NavFn、Dijkstra、Theta*、FAR 四个规划器，
`planning_options.proto` 里也没有作业区域、孔洞、作业幅宽这些字段。传 `planner_id: "fields2cover"`
会找不到类——这条在[规划指南](00_guide.md)里已经写明，这里补上另一半：正确的用法是应用层直接调库，
把结果转成自己的轨迹。

## 输入输出

| 方向 | 类型 | 含义 |
|---|---|---|
| 输入 | `F2CCell` / `F2CCells` | 作业地块边界；`F2CCells` 的每个元素可带内环，用来表示树木、水池等孔洞 |
| 输入 | `F2CField` + `local_crs` | 经纬度地块；`local_crs=true` 时先投影到 UTM，算完转回原坐标系 |
| 输入 | `F2CRobot` | `width`、`cov_width`、`max_curv`、`max_diff_curv` 与两个速度，决定条带间距与可执行性 |
| 输入 | `Options` | 四段算法的选择与阈值：`hg_alg`、`sg_alg`、`rp_alg`、`pp_alg` |
| 输出 | `F2CRoute` | 条带组加连接折线，`PlanCovRoute()` 的直接结果 |
| 输出 | `F2CPath` | `PlanCovPath()` 把 Route 离散成点序列，每个点是一个 `PathState`（位置、航向、前进或后退、曲率） |

两种输出都能用：只要几何覆盖、自己带轨迹跟踪的，取 `F2CRoute`；要把路径直接喂给控制器，取 `F2CPath`。

## 算法

### 内缩出地头

地头是田边留给转弯的一圈。`hg::ConstHL` 对田地做负缓冲，得到核心区与若干内缩环，
`hg_swaths`（缺省 3）决定绕几圈：

$$
\text{core} = \text{Field} \ominus B(r),\qquad r = n \cdot w_{\text{cov}}
$$

$\ominus$ 是形态学腐蚀（多边形负缓冲），$w_{\text{cov}}$ 是作业幅宽，$n$ 是 `hg_swaths`。腐蚀之后
带孔洞的多边形仍保留内环，所以绕树作业时地头也会绕树。

### 找条带方向

条带是平行于某个方向的等间距直线束，间距等于作业幅宽。方向由配置项 `swath_angle_type` 决定，只有两种取值：`BRUTE_FORCE`（缺省）扫描候选角，`SET_ANGLE` 用给定角度（报文 `best_angle`，未给时用配置 `swath_angle`）。

扫描是整圈均匀采样，候选个数与步长：

$$
n=\left\lceil \frac{2\pi}{\Delta\theta_{\text{step}}} \right\rceil,\qquad \theta_i=i\,\Delta\theta_{\text{step}}
$$

`step_angle` 缺省 0.0174533 rad（1°），合法区间 $[10^{-4},2\pi]$，越界直接抛 `step_angle outside [1e-4,2*pi]`。条带无向，$\theta$ 与 $\theta+\pi$ 给出同一组平行线，整圈采样等于把每个方向算了两遍。

打分函数由 `swath_type`（报文里叫 `objective`）选，缺省 `NUMBER_MODIFIED`：

| 取值 | 打分依据 | 相对开销 |
|---|---|---|
| `NUMBER_MODIFIED` | 条带数加边界项，缺省 | 低 |
| `NUMBER` | 只数条带数 | 低 |
| `LENGTH` | 条带总长度 | 低 |
| `COVERAGE` | 真实覆盖面积比 | 高 |

只有 `COVERAGE` 按面积算，其余都是几何代理量：

$$
\text{coverage}=\frac{\left|\text{poly}\cap\bigcup_i \text{buffer}(\text{swath}_i,\,w/2)\right|}{\left|\text{poly}\right|}
$$

角度定下来后还要选首条线的横向落点。代码固定试 5 个相位，再按真实覆盖率择优：

$$
y_i=(\phi+i)\,w,\quad i=0,1,2,\dots,\qquad \phi\in\{0.5,\,0.125,\,0.375,\,0.625,\,0.875\}
$$

第一条线落在距离最小边 $\phi\,w$ 的位置，相位只改变行束相对地块的横向落点，行距仍是 $w$。它对窄条地块影响明显：落点偏半个幅宽，一端就多出一条盖不住的带子。这一层用 `FieldCoverage` 逐相位算面积比取最大，是整条流水线里唯一按面积择优的地方，与 `swath_type` 选什么无关。

没有「不足 98% 就换角度重试」这一步：角度之间只比打分函数，覆盖率只在相位之间比较。覆盖率不够时该做的，是把 `swath_type` 换成 `COVERAGE`，或者用 `SET_ANGLE` 直接给一个更好的角度。

### 排访问顺序

两个图：`shortest_graph` 连条带端点与田界（保证连接不穿出田外），`coverage_graph` 表达条带方向与
条带之间的移动代价。求解是两段：

$$
\text{greedy}:\ \ \text{从仓库点出发，每次跳到代价最小的未访问节点}
$$

然后 2-opt：反复尝试反转一段 $[i,k]$，只要总代价下降就接受，直到没有改进或到达时限
`time_limit_seconds`。

这是标准的最近邻 + 2-opt 组合：快、可预测，但没有最优性保证，节点多时结果依赖初始贪心路径。

### 连转弯

条带之间的连接要满足最小转弯半径。四种转弯算法：

| `pp_alg` | 取值 | 说明 |
|---|---|---|
| `DUBINS` | 缺省 | 基础 Dubins 曲线 |
| `DUBINS_CC` | 可选 | Dubins 的连续曲率变体 |
| `REEDS_SHEPP` | 可选 | 允许后退段的 Reeds–Shepp |
| `REEDS_SHEPP_HC` | 可选 | Reeds–Shepp 的高曲率变体 |

四个枚举都能被 `pp_alg` 接受。按实现文档的说明，**只有普通 Reeds–Shepp 的搜索允许后退**，所以需要
倒车接缝时要选 `REEDS_SHEPP`；这一点在代码里没有额外的开关，靠选枚举决定。

候选连接先按「直接转 / 沿折线圆滑」生成，再校验：是否穿出田界、是否切进孔洞、段是否连续、采样曲率是否
超限。全不过就进入姿态搜索（二维距离图引导 + 恒曲率运动原语 + 末段接精确姿态）。**只有普通 Reeds–Shepp
允许后退**——要倒车接缝就必须换它。

## 数据流

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  F["Cells / Field"] --> I["地头内缩 → 核心区"]
  I --> S["条带生成：方向打分<br/>5 相位按面积择优"]
  S --> O["访问顺序：最短图 + 覆盖图 → 贪心 + 2-opt"]
  O --> T["转弯连接：DUBINS / RS / 姿态搜索"]
  T --> PS["PathState：航向、前进/后退、曲率"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class F,I,S,T process
  class O,PS data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

`PlanCovRoute()` 返回 `Route`（条带组 + 连接折线），`PlanCovPath()` 在此基础上再调用
`pp::PathPlanning::PlanPath()` 生成离散路径。带 `Field` 的重载会按 `local_crs` 决定是否先投影到 UTM、
算完再转回原坐标系。

## 参数

`Options` 是库层的八个字段，缺省值取自 `fields2cover.hpp`。任务层还有一层配置，名字不同、缺省值也不同：`swath_angle_type`（`BRUTE_FORCE`）、`swath_type`（`NUMBER_MODIFIED`）、`step_angle`（1°）、`swath_angle`（0）、`allow_overlap`（false）。报文 `SwathMode` 的 `mode` 与 `objective` 必须同时给，只给一个会抛 `Swath override requires both mode and objective`。

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `hg_alg` | HGAlg 枚举，`CONST` | 地头生成方式 | 设 `NONE` 就没有地头，转弯会顶到田边 |
| `hg_swaths` | int，3 | 地头绕几圈（乘幅宽） | 太小转弯半径不够，太大地头占掉太多面积 |
| `sg_alg` | SGAlg 枚举，`BRUTE_FORCE` | 条带方向搜索方式 | 改 `GIVEN_ANGLE` 后必须同时给 `sg_angle` |
| `sg_angle` | double，0.0 | `GIVEN_ANGLE` 时的固定方向，弧度 | 只有配 `GIVEN_ANGLE` 才生效 |
| `sg_obj` | SGObjFunc 枚举，`N_SWATH_MOD` | 方向评分目标 | 换成只看条带数会忽略边界浪费 |
| `rp_alg` | RPAlg 枚举，`SHORTEST_ROUTE` | 访问顺序 | 当前只有这一个值可用 |
| `pp_alg` | PPAlg 枚举，`DUBINS` | 转弯算法 | 需要倒车接缝时要换 `REEDS_SHEPP` |
| `decomp_alg` / `decomp_angle` | DecompAlg 枚举 / double，`NONE` / 0.0 | 分块策略与角度 | 当前只有 `NONE`，设别的也没有实现 |

机器人侧参数在 `types::Robot`，构造函数的三个缺省值要特别注意：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `width` | double，构造必填 | 车宽，米 | 填 0 或负数时构造函数直接抛 `out_of_range` |
| `cov_width` | double，0.0 | 作业幅宽，米 | 代码把 0 解释为「等于车宽」，条带之间零重叠 |
| `max_curv` | double，1.0 | 最大曲率，1/米 | 调大允许更急的弯，与底盘最小转弯半径不符时路径不可执行 |
| `max_diff_curv` | double，0.3 | 曲率变化率上限 | 过大时方向盘打太快，过小时转弯段被拉长 |
| `cruise_speed_` / `turn_vel_` | double，1.0 / `std::optional` 未设置 | 直行与转弯速度，米每秒；`turn_vel_` 未设置时等于 `cruise_speed_` | 设 0 或负值时时间估计失真；转弯段与直行段分不开 |

`cov_width` 留 0 不会报错：构造函数把它替换成车宽（`types/robot.cpp` 第 39–41 行），效果是条带之间
零重叠。要让相邻条带压边，就得显式设成大于车宽；留 0 时转弯处的漏扫不会被计入覆盖率。

## 使用指南

先打开编译开关，否则源文件根本不参与构建：

```bash
cd /workspace/autonomy/src/autonomy
grep -n 'AUTONOMY_BUILD_FIELDS2COVER' autonomy/planning/CMakeLists.txt
# option(AUTONOMY_BUILD_FIELDS2COVER "..." OFF)
```

在自定义构建里打开它，再按下面的顺序调用：

```cpp
using namespace autonomy::planning::planner::fields2cover;

types::Robot robot(0.6, 1.2, 0.5, 0.3);   // 车宽、作业幅宽、最大曲率、曲率变化率
robot.SetCruiseVel(1.0);
robot.SetTurnVel(0.4);

Options opt;
opt.hg_alg = HGAlg::CONST;
opt.hg_swaths = 3;
opt.pp_alg = PPAlg::REEDS_SHEPP;          // 需要倒车接缝时

F2CCells cells = /* 从区域任务构建，外环 + 可选内环 */;
F2CRoute route = PlanCovRoute(robot, cells, opt);
```

拿到结果之后还有四件事要做，入口函数一件都不替你做：

| 步骤 | 做什么 | 不做会怎样 |
|---|---|---|
| 1 | 检查空结果与异常，转成任务失败状态 | 空路径被当成成功，车原地不动 |
| 2 | 独立验收覆盖率、边界、孔洞、全车体扫掠 | 覆盖率只有 90% 也照样发车 |
| 3 | 把 `PathState` 转成应用轨迹，保留航向与前进/后退标志 | 丢方向后倒车段会变成前进 |
| 4 | 作业区段开工具、连接与转弯段关工具 | 一路喷着药掉头 |

第三步的坑很实在：只转成一组无方向的 `Pose` 再交给通用导航，会同时丢掉「这段是倒车」和「这段在作业」
两个语义；通用平滑器还会改掉半径与贴边距离，任何后处理之后都要重新验收覆盖率。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 链接报未定义符号 | `AUTONOMY_BUILD_FIELDS2COVER=OFF`，源文件没编进去 | 打开开关重编 |
| 打开开关后 configure 失败 | 缺 Boost 或 pugixml | 装 Boost，确认 pugixml 头文件在 `autolink/thirdparty` |
| 条带间距为 0 或异常 | `Robot.cov_width` 没设 | 按实际作业幅宽设置 |
| 转弯顶到田边 | `hg_alg` 被设成 `NONE`，或 `hg_swaths` 太小 | 用 `CONST` 并加大圈数 |
| 覆盖率明显不足 | 打分用的是几何代理量，没按面积算 | 换 `swath_type: COVERAGE`，或用 `SET_ANGLE` 人工给角度 |
| 倒车段变成前进 | 转换轨迹时丢了 `dir` | 保留前进/后退标志 |
| 结果顺序明显绕远 | 贪心初始路径差、2-opt 时限太短 | 加大 `time_limit_seconds` |
| 设了 `decomp_alg` 却没变化 | 只有 `NONE`，其余被注释 | 需要分块就直接调用分解类 |

## 小结

覆盖规划是一条四段流水线：负缓冲出地头、按方向打分并试 5 个相位生成条带、
在两张图上做贪心加 2-opt 排序、用 Dubins 或 Reeds–Shepp 把条带连起来。它默认不参与编译，
顶层只有一种分块、一种排序，`Options` 也只有八个字段。要用它，先确认开关与 `cov_width`，再自己补
验收与轨迹转换。

## 延伸阅读

- 规划器插件与选型：[规划器总览](02_planner_algorithms.md)
- 覆盖任务怎么调它：[任务架构](../17_Tasks/05_architecture.md)
- 局部代价与膨胀：[代价地图](../07_Map/03_costmap2d.md)

接下来读：[规划综述](09_survey.md)。
