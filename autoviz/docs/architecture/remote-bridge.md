# 远程 Autolink Bridge 客户端

`autoviz/bridge/RemoteBridgeClient` 连接独立进程 `autolink_bridge`，子协议为 `autolink.websocket.v1`。默认地址 `ws://127.0.0.1:8765/`。连接后读取 `serverInfo.capabilities`，仅调用服务端实际开放的操作。

同目录下的 `ws_server` / `ws_bridge` 是 Autoviz **内嵌**的简化 WebSocket 服务，协议不同，不可与 `RemoteBridgeClient` 混用。

服务端规范见 [Autolink WebSocket Bridge](../../../autolink/docs/source/tools/bridge.md)。

## 数据路径

```text
autolink_bridge (autolink.websocket.v1)
        │
        ▼
 RemoteBridgeClient
        │
        ├─ 话题帧 ──► Display / TF / Image
        ├─ 连接图 ──► Channel Graph
        ├─ 服务目录 ──► Service 面板（二进制 protobuf 调用）
        ├─ 参数 ──► Bridge → Remote parameters
        ├─ 诊断 ──► Bridge → Diagnostics
        └─ 资源 ──► Download resource / Robot Model
```

本机 Autolink 路径仍走 `common/interaction/`，不经 WebSocket。`--bridge-url` 将频道选择器、Display 与 TF 接到远端；断线后按话题名恢复订阅。

## 握手

| 项 | 行为 |
|----|------|
| 子协议 | 优先 `QWebSocketHandshakeOptions`（Qt ≥ 6.4）；Qt 6.2 写入 `Sec-WebSocket-Protocol` |
| 认证 | `--bridge-token-file` 对应 `Authorization: Bearer` |
| `sessionId` | 同一服务端实例共享；重连后 `sessionGeneration` 递增 |
| 能力 | `canPublishRaw`、`canFetchAssetMetadata` 等由 `capabilities` 派生 |

## 客户端实现对照

| 能力 / 操作 | 客户端 | 界面 |
|-------------|--------|------|
| 订阅（含 `minIntervalMs`、`latestOnly`、`maxPayloadBytes`、JSON 频道改 protobuf） | `setWanted`、`setMinIntervalMs` | 频道选择器、Diagnostics 间隔 |
| `unsubscribe` 带请求 `id` | `removeSubscription` | 取消订阅 |
| `listServices` 分页 | `refreshServiceCatalog` | Service 刷新 |
| 二进制 `callService`（opcode `0x02`） | `callService` | Service 面板 |
| JSON `callService`（`encoding: json` + `value`） | `callServiceJson` | 客户端 API；失败匹配 `serviceCallFailure` |
| `serviceCallEvents` | `setServiceCallEventsWanted` | Diagnostics 复选框 |
| `clientPublish` + Ack / Deadline / Schema | `publishOnce`、`startLoopPublisher` | Publish 面板 |
| 无 Ack 发布 | 二进制 opcode `0x01`，发送后完成本地发布 | 不经 JSON `publish`，不等待 `publishResult` |
| `clientPublishRaw` | `encoding: raw`，`schemaName: autolink.message.RawMessage` | 消息类型为 RawMessage 时 |
| `getParameters` / 写 / 删 | `readParameters`（可选 `parameterNames`）、`writeParameter`、`unsetParameter` | Remote parameters |
| 参数监听 | `setParameterWatch`；空名列表为 `setParameterWatchAll` | Watch selected / Watch all |
| `getDiagnostics` / `getChannelDiagnostics` | `readDiagnostics`、`readChannelDiagnostics` | Diagnostics |
| 连接图（增量 / 断档 resync / `connectionGraphPages`） | `addGraphViewer` | Channel Graph |
| `fetchAsset` 二进制 | `fetchAsset` | Robot Model、Download |
| JSON Base64 | `fetchAssetJson` | 客户端 API |
| `metadataOnly` | `probeAsset`；声明 `assetMetadata` 时分片下载先探测元数据 | Download resource |
| `time` | `serverTimeNanoseconds` | Time 面板 Bridge Time |

## 二进制 opcode

服务端出站：`1` 话题数据、`2` 时钟、`3` 服务应答、`4` 资源应答。

客户端出站：

| opcode | 条件 | 帧头 |
|--------|------|------|
| `0x01` | 无 `clientPublishAck` | 1 + 小端 `channelId` + 载荷 |
| `0x02` | 服务调用 | 服务 ID、call ID、编码长度、`protobuf`、载荷 |
| `0x03` | 有 Ack | 请求 ID + channel ID + 载荷 |
| `0x04` | 有 Deadline | 在 `0x03` 上附加 `maxQueueMs` |

## 验证

```bash
# SpaceHero：勿对超项目执行 cmake 重新配置（OMPL 缓存可能关掉 BUILD_AUTOVIZ）
QT_QPA_PLATFORM=offscreen ./bin/autoviz_remote_bridge_client_test
```

`AUTOVIZ_BUILD_CORE_TESTS=ON` 时构建该测试。修改 `libautoviz.so` 后须重启 Autoviz。
