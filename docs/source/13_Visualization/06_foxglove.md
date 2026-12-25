# Foxglove 远程可视化

Foxglove 是浏览器里的可视化工具，通过 WebSocket 接收数据。它解决的是「不在车边也能看」
的问题，代价是一条转换链路。

:::{warning}
**autoviz 自带的 WebSocket 服务器不是 Foxglove 服务端。** 它用的是自有帧格式：二进制帧的头是
13 字节，`opcode(1) + channel_id(u32 LE) + timestamp_ns(u64 LE)`，其后紧跟 protobuf 业务字节；
文本帧给出通道名、类型与 `schema`（base64 的 `FileDescriptorSet`）。Foxglove 客户端解不了这套
帧，要用它得自己写转换。
:::

## 接入结构

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  CH["通道"] --> BR["桥接进程"]
  BR --> WS["WebSocket"]
  WS --> B["浏览器"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class BR,WS process
  class CH data
  class B external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

桥接进程把通道数据转成 WebSocket 消息。它可以独立启停，也可以是 autoviz 自己：autoviz
用 `--ws-port` 起内嵌服务器（缺省 8765，`0` 关闭），也能用 `--bridge-url` 反过来连远端
bridge，此时它只是客户端。四条路径的差别与门槛见[RViz2 与 ROS 2](07_rviz2_ros2.md)里的对照图。

![三条链路里转换器分别站在哪一端](images/fig_foxglove_paths.png)

三行从左到右是同一条通道的三种接法：内嵌服务端、反过来做客端、独立进程。看的时候只要问一句
「WebSocket 服务端在哪台机器上」，就能判断该配 `--ws-port` 还是 `--bridge-url`；只有中间那一行
需要令牌文件，也只有它要求 `wss://` 或回环地址。

远程客户端带令牌时走标准头：`Authorization: Bearer <token>`，令牌从
`--bridge-token-file` 指定的文件读入，不放在命令行上。

三个启动参数决定它站在哪一侧：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--ws-port` | int，8765（`0` 关闭） | 起内嵌服务端 | 端口被占时服务端启动失败，日志里才看得到 |
| `--bridge-url` | string，空 | 反过来连远端 bridge，只作为客户端 | 不是 `ws://`/`wss://` 或路径不是 `/` 时被拒 |
| `--bridge-token-file` | 路径，空 | 从文件读 Bearer 令牌 | 明文 `ws://` 配令牌会被拒，只允许 `wss` 或回环地址 |
| `--bridge-latest-topic` | string，可重复，空 | 只订阅最新帧的通道 | 不与 `--bridge-url` 同用时无效 |

第三条是刻意加的校验：令牌走明文传输等于公开。第四条是带宽手段——把高频通道降成"只留最新"。

## autolink bridge 的关键参数

真正提供 Foxglove 服务端的是 `autolink bridge`。缺省只监听本机，且不设白名单：

| 参数 | 类型与默认值 | 作用 | 调错的后果 |
|---|---|---|---|
| `--protocol` | string，`autolink`；可选 `foxglove` | 握手子协议 | 选错时 Foxglove 客户端直接断开 |
| `--encoding` | string，`protobuf`；可选 `json` | 载荷编码 | `json` 体积大，带宽先满 |
| `--host` / `-p,--port` | string，`127.0.0.1` / int，`8765` | 绑定地址与端口 | 绑 `0.0.0.0` 等于把数据暴露到局域网 |
| `--topic-whitelist` | 正则，可重复，默认全放行 | 允许暴露的通道 | 不设白名单时所有通道都可被订阅 |
| `--auth-token-file` | 路径，空 | 握手时校验 Bearer 令牌 | 明文 `ws://` 配令牌会被拒 |
| `--tls-certificate` | PEM 路径，空 | 启用 WSS | 证书链不全时浏览器握手失败 |
| `--max-clients` | int，`0`（取工作线程上限） | 并发客户端上限 | 设太大时连接数拖慢推送 |
| `--send-buffer-limit` | 字节，`10000000` | 单客户端排队上限 | 太小丢帧，太大内存上涨 |

最小启动示例：只暴露感知通道，开 WSS 与令牌。

```bash
autolink bridge --protocol foxglove --encoding protobuf \
  --host 0.0.0.0 --port 8765 \
  --topic-whitelist '^/perception/.*' \
  --tls-certificate /etc/autonomy/server.pem \
  --auth-token-file /etc/autonomy/bridge.token
```

## 何时使用

| 场景 | 是否合适 |
|---|---|
| 远程查看现场状态 | 合适 |
| 多人同时观察 | 合适 |
| 高频点云调试 | 不合适，带宽不足 |
| 延迟敏感的判断 | 不合适 |

第三、四行是硬限制：网络往返与浏览器渲染都无法与本地程序相比。

## 带宽与降采样

| 数据 | 原始带宽 | 建议 |
|---|---|---|
| 位姿 | 小 | 原样转发 |
| 激光 | 中 | 可原样 |
| 图像 | 大 | 降分辨率或降帧率 |
| 点云 | 很大 | 强降采样 |

第三、四行必须降采样，否则链路上限先于网络上限成为瓶颈。

## 安全

| 项 | 建议 |
|---|---|
| 网络暴露 | 仅内网或经隧道 |
| 认证 | 由外层网关负责 |
| 只读 | 远程端默认只观察 |

第二条很重要：桥接本身不提供账号体系，暴露到公网等于公开数据。

## 与 autoviz 的分工

| 任务 | autoviz | Foxglove |
|---|---|---|
| 高频调试 | 是 | 否 |
| 远程巡检 | 否 | 是 |
| 录像回放 | 是 | 是 |
| 多人会诊 | 一般 | 是 |

两者可以同时开：本地看细节，远程看整体。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 页面无数据 | 桥接未启动 | 检查进程与端口 |
| 画面卡顿 | 带宽不足 | 降采样 |
| 时间轴错乱 | 时间戳不单调 | 检查桥接转换 |
| 连不上 | 网络或端口被拦 | 检查防火墙 |

## 小结

Foxglove 用「一条转换链路」换取远程能力。适合观察与协作，不适合高频调试与延迟敏感判断。

## 延伸阅读

- 桥接实现： [通信桥接章节](../15_Bridge/00_guide.md)
- 本地工具： [autoviz](08_autoviz.md)
- 工具对照：[概览](01_overview.md)
