# 预测架构

预测域的代码结构按「流水线四段」组织，每段一个目录。当前四段都只有说明文档；服务器只有
声明，组件是空文件，整个域不产出进程。

![目录现状与可用的运动模型](images/fig_prediction_status.png)

左边按文件逐个标注状态：两处「空壳」是接口与 proto，五处「无实现」是服务器、组件与三个
目录，最后一行说明构建产物只有库。右侧是同一份代码里真正可调用部分的说明。

## 代码结构

```text
autonomy/prediction
 ├── prediction_server       进程级装配
 ├── prediction_component    组件封装
 ├── common/                 接口定义
 ├── pipeline/               阶段编排（待实现）
 ├── predictor/              预测算法（待实现）
 ├── evaluator/              精度评估（待实现）
 └── container/              目标容器（待实现）
```

前三个是有文件但没实现，后四个是结构预留。这种「先定结构、后填实现」的做法在大型工程中
常见，代价是读者容易误判完成度：`PredictionServer` 有构造与析构声明，
`prediction_server.cpp` 里却没有定义，任何实例化都会在链接期报未定义符号。

## 数据流：四段流水线

| 阶段 | 输入 | 输出 |
|---|---|---|
| 容器 | 跟踪结果 | 目标历史轨迹 |
| 预测器 | 历史轨迹 | 未来轨迹 |
| 评估器 | 预测与真值 | 精度指标 |
| 管道 | 上述组合 | 对外输出 |

四段是串行关系，顺序不可换：没有历史就没有外推，没有真值就没有评估。

## 服务器与组件

| 对象 | 职责 | 当前行为 |
|---|---|---|
| 服务器 | 加载配置、创建组件 | 只有声明，未定义，实例化即链接失败 |
| 组件 | 持有接口实现 | 两个文件都是 0 行 |

所以不存在「启动了但没输出」这种状态——这个域根本起不来。要接入，先按上一张图右下角的
四步补齐实现，再谈通道与参数。

## 与公共库的关系

运动模型放在公共库，不在预测域内：

| 模块 | 位置 | 被谁使用 |
|---|---|---|
| 运动模型接口 | `autonomy/common/motion_model/` | `KalmanFilter`；预测器可直接复用 |
| 线性模型 | 同上 | 前向仿真 |
| 差速模型 | 同上 | 圆弧外推 |
| 静止模型 | 同上 | 保守处理 |

把模型放进公共库的理由是**滤波器需要它**：`KalmanFilter` 的模板参数就是运动模型类型，
放在定位域内会让别处无法复用。控制器走的是另一条路——MPPI 自带 `motion_models.hpp`，
所以「控制器与预测器共用一套模型」这个说法在当前代码里不成立。

## 扩展点

| 想扩展 | 改哪里 | 影响 |
|---|---|---|
| 新算法 | `predictor/` | 单段 |
| 新指标 | `evaluator/` | 单段 |
| 新输出格式 | `pipeline/` | 接口 |
| 新参数 | 配置结构 | 全体 |

第三条影响最大：输出格式变化会同时影响规划与可视化。

## 接入顺序

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["配置结构"] --> B["容器"] --> C["预测器"] --> D["评估器"] --> E["管道"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D,E process
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

先定参数，再做容器，最后编排。顺序反过来会出现「管道写好了但不知道输入从哪来」。

## 小结

预测架构是「三实体 + 四预留」：服务器、组件、接口已成，流水线四段待填。运动模型在公共
库，被滤波器使用、供预测器复用。

## 延伸阅读

- 使用方式：[使用指南](04_usage.md)
- 模型细节：[运动模型](06_motion_models.md)
- 控制器侧用法： [控制章节的 MPPI 控制器](../09_Control/controller/02_mppi_controller.md)
