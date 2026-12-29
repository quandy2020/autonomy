# 无人驾驶数据闭环对机器人 Autoloop 的架构增强

无人驾驶（Tesla Data Engine / 华为 ADS / 小鹏 / 理想等）已在百万级里程上验证了**数据驱动飞轮**的工程方法论。但商业/通用机器人与自动驾驶存在明显业务差异（如室内外弱网/充电桩回传、端侧算力受限、BT + 策略混合栈、医院/写字楼/家庭强隐私合规）。

本文档总结将无人驾驶成熟实践**按机器人业务特点裁剪并落地到 `autoloop`** 的 6 项核心增强。

---

## 1. 无人驾驶 vs 机器人业务差异与适配策略

| 维度 | 无人驾驶典型方案 | 机器人业务特点 | `autoloop` 适配方案 |
|---|---|---|---|
| **在线验证** | 车端影子模式（Shadow Mode）静默对比人类/老模型 | 主栈为 BT + 规划/控制，已有 `/navigation/cmd_vel_candidate` | 在 `recorder` 热路径旁路比对 `/cmd_vel` vs `/navigation/cmd_vel_candidate`，输出 `TRIGGER_SHADOW_DIVERGENCE` 与在线一致率 |
| **长尾采集** | 云端下发动态 Trigger Campaign + 车队总配额 | 机器人机队规模小、单机存储/带宽紧，不能静态硬编码阈值 | `TriggerCampaignManager` 支持云端下发采集任务（配额、过期时间、冷却、前/后切片窗），收满即停 |
| **回传治理** | 4G/5G 传事件摘要，Wi-Fi/充电站回传大文件 | 移动机器人常脱离 Wi-Fi，定时回充电桩 | `UploadPolicy` 支持 `require_wifi`/`require_charging`/`max_bytes_budget` + 两阶段 `metadata_only`，P0 安全事件豁免门禁 |
| **数据合规** | 人脸/车牌脱敏后再入湖 | 商用/家用场景对人脸、工牌、私密环境更敏感 | `PrivacyGate` 作为云端硬门禁，未脱敏相机 episode 禁止进入训练集 |
| **难例飞轮** | Active Learning 挖掘 + 失败自动进永久回归集 | 容易陷入"堆大量重复平淡成功数据"的陷阱 | `HardExampleMiner` 综合严重度、影子分歧、不确定度与场景稀缺度打分，且自动将确认的 P0 失败晋升为固定种子回归场景 |
| **安全放量** | Shadow → Canary → 阶梯放量 → 自动熔断回滚 | 实机物理碰撞/客诉成本极高，不可一步全量 OTA | `CanaryRolloutController` 管理 `Shadow(0%) → 5% → 25% → 50% → 100%`，安全事件（MPD）零容忍触发熔断并联动 `LocalRegistry::Rollback()` |

---

## 2. 落地模块映射

```mermaid
flowchart LR
  subgraph Edge["机上增强 (autoloop/robot)"]
    SM["Shadow Mode (recorder/trigger)"] --> UP["UploadPolicy (Wi-Fi/充电/两阶段)"]
    TC["TriggerCampaignManager (配额/过期)"] --> UP
  end

  subgraph Cloud["云端增强 (autoloop/cloud)"]
    PG["PrivacyGate (脱敏合规门禁)"] --> HM["HardExampleMiner (难例评分)"]
    HM -->|Top-K 难例| TR["Dataset & Training"]
    HM -->|P0 确认失败| REG["RegressionSet (永久防回归)"]
    TR --> CR["CanaryRolloutController (阶梯放量)"]
    REG --> CR
  end

  UP --> PG
  CR -.->|熔断信号| RB["model_sync::Rollback()"]
```

| 能力 | 源码路径 | 核心接口 |
|---|---|---|
| **机上影子模式** | `autoloop/robot/recorder/trigger.{hpp,cpp}`、`recorder.{hpp,cpp}`、`evidence.proto` | `TriggerEngine::OnShadowComparison()`、`shadow_agreement_rate()`、`TRIGGER_SHADOW_DIVERGENCE` |
| **云端动态触发任务** | `autoloop/robot/data_agent/trigger_manager/trigger_campaign.{hpp,cpp}` | `TriggerCampaignManager::UpsertCampaign()`、`Evaluate()`（配额、过期、冷却、前后窗） |
| **带宽/充电态/两阶段上传** | `autoloop/robot/recorder/upload.{hpp,cpp}` | `UploadEpisodesWithPolicy()`（P0 优先且豁免门禁、`metadata_only` 两阶段、`max_bytes_budget`） |
| **隐私脱敏门禁** | `autoloop/cloud/ingestion/record_receiver/privacy_gate.{hpp,cpp}` | `PrivacyGate::Evaluate()`（无相机放行、有相机强校验 `desensitized` / `face_blur_applied` / `privacy_policy_version`） |
| **难例挖掘与回归沉淀** | `autoloop/cloud/governance/auto_label/hard_example_miner.{hpp,cpp}` | `HardExampleMiner::MineTopK()`、`PromoteToRegression()` |
| **金丝雀灰度与自动回滚** | `autoloop/cloud/publishing/model_publisher/canary_rollout.{hpp,cpp}` | `CanaryRolloutController::Start()`、`Evaluate()`（`Shadow→5%→25%→50%→100%` + `kRolledBack`） |
