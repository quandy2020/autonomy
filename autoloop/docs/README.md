# Autoloop 文档中心

`autoloop` 是面向机器人的**端云数据闭环系统**：机上以旁路方式采集运行证据并分级上传，云端完成入库校验、格式转换、数据治理、离线训练与发布，再通过 `model_sync` 原子回灌到机器人端。

> `autoloop` 不替代 `autonomy` 的感知、定位、规划与控制主栈，录制与安全监控进程严禁发布 `/cmd_vel` 控制指令。

## 文档目录

| 文档 | 内容 | 适合场景 |
|---|---|---|
| [01_architecture.md](01_architecture.md) | 端云总架构、三大不变量、L0–L6 分层模型、系统边界与落盘结构 | 理解整体设计与分层职责 |
| [02_workflows.md](02_workflows.md) | 端云闭环流程、机上采集/触发状态机、L1→L6 证据链、回放裁决与模型回灌流程 | 梳理端到端数据流与状态流转 |
| [03_modules.md](03_modules.md) | `common` / `robot` / `cloud` 全模块职责、源码映射、Proto 与产物 Schema | 二次开发、接口对接与代码走读 |
| [04_usage.md](04_usage.md) | 构建选项、环境变量、配置预设、Launch、`autoloop.recorder` / `autoloop-convert` CLI、HIL 安全规程与排障 | 部署、运行、回放、CI 门禁与故障排查 |
| [05_ad_inspired_enhancements.md](05_ad_inspired_enhancements.md) | 参考无人驾驶数据闭环的 6 项机器人增强（影子模式、动态触发配额、弱网/充电分级回传、隐私脱敏、难例挖掘、金丝雀自动回滚） | 工业级数据飞轮演进与架构参考 |
| [06_first_principles.md](06_first_principles.md) | 从第一性原理证明 `autoloop` 的正确性、稳定性与安全性（五条公理与机械化保障） | 架构评审、安全审计与核心不变量理解 |

## 快速导航

- **首次上手**：[01_architecture.md](01_architecture.md) → [04_usage.md](04_usage.md)
- **排查数据为何进了 `diagnostics/`**：查看 [01_architecture.md](01_architecture.md#三大核心不变量) 与 [04_usage.md](04_usage.md#常见故障排查)
- **接入新的触发器 / 回放剖面 / 云端转换**：查看 [02_workflows.md](02_workflows.md) 与 [03_modules.md](03_modules.md)
- **主仓库文档入口**：[`../../docs/source/10_autoloop/00_guide.md`](../../docs/source/10_autoloop/00_guide.md)
