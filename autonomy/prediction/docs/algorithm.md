# 算法流程与数学模型

## 1. 端到端预测流水线

```mermaid
flowchart LR
    A["输入：nav_msgs::Agents\n(frame_id, stamp, agents[])"] --> B["AgentContainer::Update\n• 校验坐标系与单调时间戳\n• 校验正整数唯一 ID 与有限值\n• 速度毛刺钳位(max_agent_speed)\n• 有限差分速度补齐 + 指数滤波\n• 过期轨迹清理(history_window_sec)"]
    B --> C["规划周期查询\nPredictionServer::Predict(t_query, ego_x, ego_y)"]
    C --> D{"AgentContainer::IsHealthy(t_query)\n0 <= t_query - last_time <= stale_timeout_sec ?"}
    D -- 否 --> E["返回 false (healthy = false)\n上游 Navigation 触发安全全停"]
    D -- 是 --> F["按 ID 升序导出活跃 TrackState"]
    F --> G["IntentEvaluator::Evaluate\n• 静止主体 -> 单模态 {1.0}\n• 运动主体 -> 4 模态 [Nominal, Left, Right, Yield]\n• 近距朝向自车时提升 Yield 先验"]
    G --> H["MultimodalPredictor::Predict\n• 保持 Agent::id 与当前位置一致\n• 旋转/缩放线速度构造多模态假设"]
    H --> I["输出 PredictionSnapshot\n直接喂入 behavior::Request::predictions"]
```

---

## 2. 核心算法细节

### 2.1 速度毛刺钳位与指数滤波（`AgentContainer::Update`）

对每个有效观测主体 $i$（`id > 0` 且本帧唯一）：
1. **毛刺钳位**：若输入速度模长 $\|v^{\text{obs}}\|_2 > v_{\max}^{\text{agent}}$（`max_agent_speed`，默认 `5.0 m/s`），按原方向等比例缩放至 $v_{\max}^{\text{agent}}$。
2. **有限差分补齐**：若感知未提供线速度（$\|v^{\text{obs}}\|_2 < 10^{-6}$）但相邻帧位移 $\|p_t - p_{t-\Delta t}\|_2 > 10^{-4}$，使用 $\frac{p_t - p_{t-\Delta t}}{\Delta t}$ 估计速度并再次执行毛刺钳位。
3. **指数平滑滤波**：

$$
v_t = \alpha_v v^{\text{obs}} + (1 - \alpha_v) v_{t-\Delta t}, \qquad \alpha_v \in [0.05, 1.0]
$$

4. **滑动过期与健康门控**：清理 `last_time < now - history_window_sec` 的消失目标；查询时刻 `query_time` 若满足 `query_time - last_time > stale_timeout_sec`，则 `IsHealthy()` 返回 `false`，防止规划器使用过期或空观测。

---

### 2.2 固定顺序上下文意图评估与地图可行性过滤（`IntentEvaluator::Evaluate`）

- **静止主体防突发起步**：当主体速度 $s = \|v\|_2 < v_{\min}^{\text{move}}$ 时：
  - 若感知提供了有效朝向 `yaw` 且 `stationary_start_speed > 0`，输出 2 模态 **`[StayStill (1-p), StartForward (p)]`**（默认 `[0.8, 0.2]`，起步速度 `0.4 m/s` 沿 `yaw` 方向），防止机器人贴边高速擦过站立行人；
  - 否则退化为单模态 `[1.0]`。
- **运动主体 4 模态**：严格按固定下标输出 `[0]=Nominal, [1]=Left, [2]=Right, [3]=Yield`，基准先验 `(0.55, 0.175, 0.175, 0.10)`。
- **自车交互上下文修正**：计算主体指向自车的向量 $r = p_{\text{ego}} - p_i$ 及速度夹角余弦 $\cos\phi = \frac{r \cdot v}{\|r\|_2 \|v\|_2}$。当 $\|r\|_2 < 2.5\text{ m}$ 且 $\cos\phi > 0.5$ 时，按距离与朝向平滑增加礼让先验：

$$
\Delta w_{\text{yield}} = 0.15 \left(1 - \frac{\|r\|_2}{2.5}\right) \cos\phi, \qquad
w_{\text{yield}} \leftarrow w_{\text{yield}} + \Delta w_{\text{yield}}, \qquad
w_{\text{nominal}} \leftarrow w_{\text{nominal}} - \Delta w_{\text{yield}}
$$

- **地图感知可行性过滤（`FreeCheck`）**：当调用方传入可选静态占用查询 `is_free(x, y, radius)` 时，沿每个候选模态速度前向探测 `0.6 s` 处位置；若落入静态墙体/障碍，则将该模态权重衰减至 $10^{-3} w_m$ 并重新归一化——既将 ~99.9% 概率质量集中到真实可通行方向，又保持全部权重严格为正且模态下标顺序跨周期不变（完全兼容 `behavior::BeliefFilter`）。

---

### 2.3 多模态速度扇构造（`MultimodalPredictor::Predict`）

给定滤波速度 $v = (v_x, v_y)$、偏航扩展半角 $\delta$（`lateral_spread_rad`）与礼让减速比例 $\gamma$（`yield_speed_scale`），生成 4 个同 `id`、同位置的 `nav_msgs::Agent` 假设：

- **Mode 0（Nominal）**：$(v_x,\; v_y)$
- **Mode 1（Left）**：$(v_x\cos\delta - v_y\sin\delta,\; v_x\sin\delta + v_y\cos\delta)$
- **Mode 2（Right）**：$(v_x\cos\delta + v_y\sin\delta,\; -v_x\sin\delta + v_y\cos\delta)$
- **Mode 3（Yield）**：$(\gamma v_x,\; \gamma v_y)$
