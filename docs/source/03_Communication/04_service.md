# 服务

服务是同步问答：客户端发一个请求，服务端返回一个响应，调用方等待结果或超时。它适合
「有明确答案、耗时可控」的操作，例如查询地图尺寸、切换运行模式、请求一次重定位。

## 语义边界

| 特性 | 服务 | 通道 |
|---|---|---|
| 方向 | 一问一答 | 单向广播 |
| 调用方 | 明确的服务名 | 任意订阅者 |
| 阻塞 | 是，带超时 | 否 |
| 适合 | 查询、命令、配置切换 | 数据流、状态 |

判断标准：需要「回答」用服务，需要「流动」用通道。用服务搬大数据会占用调用线程；
用通道模拟问答则会退化成轮询。

## 服务端

![一次服务往返与超时分支](images/fig_service_seq.png)

左图的竖直虚线是时间轴：请求发出后客户端阻塞，直到响应回来或超时。超时只结束客户端的
等待，服务端已经开始的计算不会被打断——这是绝大多数「明明算完了却没结果」的来源。

处理函数的签名是固定的两参数形式，第一个是请求，第二个是待填充的响应：

```cpp
auto service = node->CreateService<QueryRequest, QueryResponse>(
    "/map/query",
    [](const std::shared_ptr<QueryRequest>& req,
       std::shared_ptr<QueryResponse>& res) {
      res->set_ok(true);
      res->set_cells(lookup(req->cell_id()));
    });
```

处理函数必须短小：它运行在分发线程上，耗时直接体现为客户端的等待时间。需要长耗时时，
改用延迟应答变体。

## 延迟应答

同步处理无法覆盖「需要等待外部事件」的场景（例如等待一次路径规划完成）。延迟应答把
响应推迟到稍后填充：

```cpp
std::shared_ptr<Service<QueryRequest, QueryResponse>> service;
service = node->CreateDeferredService<QueryRequest, QueryResponse>(
    "/get_plan",
    [&](const std::shared_ptr<QueryRequest>& req,
        const transport::MessageInfo& header) {
      queue_.push([service, req, header] {
        auto out = std::make_shared<QueryResponse>();
        out->set_accepted(true);
        service->SendDeferredResponse(header, out);   // 任意线程都可调用
      });
    });
```

延迟应答的代价是生命周期管理：请求可能已经超时。`SendDeferredResponse` 是线程安全的，
返回 `false` 只说明服务已销毁或发送失败，不代表调用方还在等——超时之后的那次应答，
客户端已经放弃。

## 客户端

客户端由节点创建，按服务名绑定：

```cpp
auto client = node->CreateClient<QueryRequest, QueryResponse>("/map/query");
```

调用是同步的，返回值携带成功与否与响应内容。超时时间由运行时配置决定，不写在调用点，
这样同一份代码在不同部署下可以有不同的容忍度。

## 超时与失败

| 情况 | 客户端表现 | 服务端表现 |
|---|---|---|
| 服务未就绪 | 立即失败或超时 | 无 |
| 处理超过超时 | 返回超时 | 继续执行，响应被丢弃 |
| 服务端退出 | 调用失败 | 无 |
| 响应字段缺失 | 成功但内容为空 | 按默认值序列化 |

最后一行值得注意：proto3 的默认值不会区分「未设置」与「设为零」。需要区分时，用显式
状态字段（如 `ok`）而不是依赖数值判断。

## 命名与版本

| 规则 | 说明 |
|---|---|
| 名字用名词短语 | 例如 `/map/query`、`/mode/switch`（举例，不是本仓库现有的服务） |
| 请求与响应成对演进 | 加字段不改名，删字段保留编号 |
| 服务名不复用 | 语义变化时换新名字 |

请求与响应都是 protobuf 消息，字段只增不删。删除字段时必须保留编号，否则旧客户端解析
新消息会错位。

## 命令行调用

```bash
autolink service list                       # 列出服务与类型
autolink service info /map/query -a         # 提供者与请求/响应类型
autolink service call /map/query '{"cell_id": 3}' --type QueryRequest
```

命令行调用需要显式给出类型或描述集，因为 shell 里没有编译期类型信息。返回值直接打印
为文本格式，便于脚本断言。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 调用一直超时 | 服务端处理阻塞 | 缩短处理，或改延迟应答 |
| 找不到服务 | 名字不一致或服务端未启动 | `service list` 对照 |
| 响应为空 | 服务端未填字段 | 检查处理函数分支 |
| 并发调用互相等待 | 处理函数共享锁 | 缩小临界区，或改延迟应答 |

## 小结

服务的三个决定：同步还是延迟应答、处理函数是否足够短、失败时用状态字段而不是默认值。
其余都是命名与版本演进的纪律。

## 延伸阅读

- 长任务用动作：[动作](05_action.md)
- 数据流用通道：[通道](03_channel.md)
- 命令行：[开发工具章节](../18_Tools/00_guide.md)
