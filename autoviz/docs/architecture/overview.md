# 架构总览

Autoviz 借鉴 RViz2 的分层与插件模型，以 Autolink 替代 `ros_integration`。实现上为**单包**：共享库 `libautoviz` + 入口 `bin/autoviz`。

## 与 RViz2 对照

| RViz2 | Autoviz |
|-------|---------|
| `rviz2` 主程序 | `main.cpp` + `ui/` |
| `rviz_common` | `common/` + `ui/` |
| `rviz_rendering` | `rendering/`（**Ogre 1.x** 视口） |
| `ros_integration` | `common/interaction/` |
| `rviz_default_plugins` | `plugins/displays/` + `plugins/tools/`（内建注册） |
| pluginlib | `DisplayRegistry` / `ToolRegistry` + `AUTOVIZ_PLUGIN_PATH` |

## 逻辑分层

```mermaid
flowchart TB
  Apps[Autolink 应用 Writer] --> AL[Autolink Transport]
  AL --> INT[common/interaction]
  INT --> VM[VisualizationManager]
  VM --> DISP[plugins]
  VM --> UI[ui]
  DISP --> REND[rendering]
  UI --> REND
```

| 层 | 职责 |
|----|------|
| `ui/` | 主窗口、Dock、属性面板、主题与 i18n |
| `common/` | VisualizationManager、DisplayContext、会话、插件注册 |
| `common/interaction/` | Autolink Node、Channel、回放（`autoviz::integration`） |
| `plugins/displays/` | Display 实现与消息绘制 |
| `rendering/` | 视口、后端、几何与拾取 |
| `plugins/tools/` | 交互工具（`move/`、`select/`、`interaction/` 等 RViz 子目录） |
| `transform/` | TF Buffer（vendored tf2） |

## 数据流

```text
Writer
  → Autolink channel
    → common/interaction（Reader / 拓扑发现）     # 本机
      → 线程安全队列
        → VisualizationManager::update（UI 线程，约 30 Hz）
          → Display::processMessage
            → rendering 更新场景
              → 帧绘制

autolink_bridge
  → RemoteBridgeClient（--bridge-url）            # 远端，autolink.websocket.v1
    → 同一 Display / TF / 面板路径
```

Display 层在本地反序列化并渲染。本机路径不经 WebSocket。`--bridge-url` 经 `RemoteBridgeClient` 拉取远端话题、服务、参数与资源；不引入 Foxglove 运行时。详见 [remote-bridge.md](remote-bridge.md)。

## 线程模型

| 规则 | 说明 |
|------|------|
| Autolink 回调 | 仅入队，不直接改渲染场景 |
| UI / 渲染线程 | `QTimer` 驱动 `update` 与绘制 |
| 重计算 | 可放到 worker，完成后回到 UI 线程提交 |

```mermaid
sequenceDiagram
  participant AL as Autolink 回调
  participant Q as Queue
  participant UI as Qt 主线程
  participant R as Render
  AL->>Q: push
  UI->>Q: pop
  UI->>UI: processMessage
  UI->>R: render
```

## 配置

会话文件 `.autoviz`（YAML）保存 Displays、Global Options、Tools、ViewController。支持导入 `.rviz`（只读映射）。

## 相关文档

- [源码模块](modules.md) · [远程 Bridge 客户端](remote-bridge.md) · [渲染后端](../rendering/backends.md) · [RViz 对齐](../parity/README.md)
