# 模块架构与目录设计

## 1. 设计原则

1. **零循环依赖**：`autonomy_prediction` 仅依赖 `autonomy_common`、`autonomy_proto`、`automsgs` 与 `Eigen`，**不反向依赖 `autonomy_planning`**，通过标准 `automsgs::msgs::nav_msgs::Agent` 与 `PredictionSnapshot` 实现松耦合对接。
2. **配置与运行时分离**：[`proto/prediction_options.proto`](../proto/prediction_options.proto) 仅定义 `proto3` 配置参数 `PredictionOptions`；热路径数据结构（`TrackState`、`IntentDistribution`、`AgentPrediction`、`PredictionSnapshot`）采用原生 C++ `struct`。
3. **单一职责与 `.hpp/.cpp` 拆分**：每个功能子目录职责单一，所有类与方法遵循 `autodriver/bridge` Doxygen 注释风格。

---

## 2. 目录结构

```text
autonomy/prediction/
├── proto/prediction_options.proto        # proto3 配置参数 PredictionOptions
├── conf/prediction.pb.txt                # 默认移动机器人预测配置
├── prediction_server.{hpp,cpp}           # 顶层线程安全服务入口（PredictionServer）
├── prediction_server_test.cpp            # GTest 单元测试套件
│
├── common/                               # 【公共接口、类型与可视化】
│   ├── prediction_interface.{hpp,cpp}    # PredictionInterface 基类
│   ├── prediction_types.{hpp,cpp}        # 原生 C++ struct 与 Default/ResolveOptions
│   └── prediction_visualizer.{hpp,cpp}   # 导出 autoviz MarkerArray（圆柱 + 多模态射线扇）
│
├── container/                            # 【感知接入、滤波与健康管理】
│   └── agent_container.{hpp,cpp}         # 坐标系/时间戳校验、速度滤波/毛刺钳位、过期清理
│
├── evaluator/                            # 【多模态意图概率评估】
│   └── intent_evaluator.{hpp,cpp}        # 固定顺序 [Nominal, Left, Right, Yield] 意图先验打分
│
├── predictor/                            # 【多模态运动假设生成】
│   └── multimodal_predictor.{hpp,cpp}    # 生成同 ID 多意图速度的 nav_msgs::Agent 集合
│
└── pipeline/                             # 【流水线编排与并发保护】
    └── prediction_pipeline.{hpp,cpp}     # 互斥保护并串联 Container -> Evaluator -> Predictor
```

---

## 3. 分层依赖关系

```mermaid
flowchart TD
    PERC["上游感知 / 仿真\n(nav_msgs::Agents)"] --> SRV["PredictionServer"]
    SRV --> PIPE["pipeline/PredictionPipeline"]
    PIPE --> CONT["container/AgentContainer"]
    PIPE --> EVAL["evaluator/IntentEvaluator"]
    PIPE --> PRED["predictor/MultimodalPredictor"]
    CONT --> TYPES["common/prediction_types"]
    EVAL --> TYPES
    PRED --> TYPES
    VIZ["common/PredictionVisualizer"] --> TYPES
    TYPES --> PROTO["proto/prediction_options.proto"]
    SRV -- "PredictionSnapshot\n(healthy + observation_time + AgentPrediction[])" --> BEH["autonomy/planning/behavior\n(Navigation::Snapshot / PomdpPlanner)"]
    VIZ -- "visualization_msgs::MarkerArray" --> AVIZ["autoviz"]
```

---

## 4. 线程安全模型

- `PredictionPipeline` 内部持有 `std::mutex`，支持感知回调线程调用 `UpdateAgents()` 与规划/控制线程并发调用 `Predict()`、`IsHealthy()`、`Reset()`。
- `Predict()` 仅在拷贝活跃 `TrackState` 列表时短暂加锁，随后的意图评估与多模态构建在锁外无竞争执行，保证规划线程低延迟读取。
