# 服务与动作

一次问答用服务，可取消的长任务用动作。两者都建立在节点之上，区别在应答模型。

服务是同步问答：客户端发一个请求，服务端返回一个响应，调用方等待结果或超时。它适合
「有明确答案、耗时可控」的操作，例如查询地图尺寸、切换运行模式、请求一次重定位。

## 服务

### 语义边界

| 特性 | 服务 | 通道 |
|---|---|---|
| 方向 | 一问一答 | 单向广播 |
| 调用方 | 明确的服务名 | 任意订阅者 |
| 阻塞 | 是，带超时 | 否 |
| 适合 | 查询、命令、配置切换 | 数据流、状态 |

判断标准：需要「回答」用服务，需要「流动」用通道。用服务搬大数据会占用调用线程；
用通道模拟问答则会退化成轮询。

### 服务端

![一次服务往返与超时分支](images/fig_service_seq.svg)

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

### 延迟应答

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

### 客户端

客户端由节点创建，按服务名绑定：

```cpp
auto client = node->CreateClient<QueryRequest, QueryResponse>("/map/query");
```

调用是同步的，返回值携带成功与否与响应内容。超时时间由运行时配置决定，不写在调用点，
这样同一份代码在不同部署下可以有不同的容忍度。

### 超时与失败

| 情况 | 客户端表现 | 服务端表现 |
|---|---|---|
| 服务未就绪 | 立即失败或超时 | 无 |
| 处理超过超时 | 返回超时 | 继续执行，响应被丢弃 |
| 服务端退出 | 调用失败 | 无 |
| 响应字段缺失 | 成功但内容为空 | 按默认值序列化 |

最后一行值得注意：proto3 的默认值不会区分「未设置」与「设为零」。需要区分时，用显式
状态字段（如 `ok`）而不是依赖数值判断。

### 命名与版本

| 规则 | 说明 |
|---|---|
| 名字用名词短语 | 例如 `/map/query`、`/mode/switch`（举例，不是本仓库现有的服务） |
| 请求与响应成对演进 | 加字段不改名，删字段保留编号 |
| 服务名不复用 | 语义变化时换新名字 |

请求与响应都是 protobuf 消息，字段只增不删。删除字段时必须保留编号，否则旧客户端解析
新消息会错位。

### 命令行调用

```bash
autolink service list                       # 列出服务与类型
autolink service info /map/query -a         # 提供者与请求/响应类型
autolink service call /map/query '{"cell_id": 3}' --type QueryRequest
```

命令行调用需要显式给出类型或描述集，因为 shell 里没有编译期类型信息。返回值直接打印
为文本格式，便于脚本断言。

### 服务的失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 调用一直超时 | 服务端处理阻塞 | 缩短处理，或改延迟应答 |
| 找不到服务 | 名字不一致或服务端未启动 | `service list` 对照 |
| 响应为空 | 服务端未填字段 | 检查处理函数分支 |
| 并发调用互相等待 | 处理函数共享锁 | 缩小临界区，或改延迟应答 |

动作面向「有过程的任务」：导航到目标点、巡检一圈、返回充电桩。它比服务多三件事——过程中
可以持续反馈、可以被取消、结果与目标分离。状态取值与 ROS 2 的 `action_msgs/GoalStatus`
一致，迁移时不需要改状态判断。

## 动作

### 问题与适用场景

一次调用可能要跑几十秒，中间要汇报进度，还要能被随时打断。用服务做这件事需要额外开一条
反馈通道并在应用层管理状态；动作把这三件事收进一个协议里。

| 场景 | 结论 | 理由 |
|---|---|---|
| 导航到点、巡检、回充 | 首选 | 需要进度与取消 |
| 一次性配置查询 | 用服务 | 无中间状态 |
| 高频传感数据 | 用通道 | 动作不适合承载数据流 |
| 需要在多台机器间编排 | 用 gRPC 桥接 | 动作只在 autolink 域内 |

### 状态机

目标从提交到终结只有一条主路径，取消是唯一的分叉：

![动作目标状态机：从 ACCEPTED 走到终态，CANCELING 是唯一中间态](images/fig_action_states.svg)

| 状态 | 值 | 含义 |
|---|---|---|
| `UNKNOWN` | 0 | 未初始化，正常流程不会停留 |
| `ACCEPTED` | 1 | 服务端已接受，尚未开始推进 |
| `EXECUTING` | 2 | 正在推进并发布反馈 |
| `CANCELING` | 3 | 已同意取消，正在收尾 |
| `SUCCEEDED` | 4 | 正常完成 |
| `CANCELED` | 5 | 按请求取消 |
| `ABORTED` | 6 | 执行失败 |

四个确认点缺一不可：目标被接受、反馈被投递、取消被确认、结果被返回。调用方在没有拿到
终结状态前，不应假设成功。

### 数据流与接口

一次动作调用在调用方与服务端之间的消息顺序如下：

```mermaid
%%{init: {'sequence': {'actorMargin': 30, 'messageMargin': 26, 'mirrorActors': false}}}%%
sequenceDiagram
  participant C as 调用方
  participant S as 服务端
  C->>S: goal
  alt 拒绝
    S-->>C: GoalResponse(REJECT)
  else 接受
    S-->>C: GoalResponse(ACCEPT_AND_EXECUTE / DEFER)
    loop 执行期间
      S-->>C: feedback（只保留最新一帧）
    end
    opt 调用方主动取消
      C->>S: cancel
      S-->>C: CancelResponse(ACCEPT / REJECT)
    end
    S-->>C: result（终止时一次）
  end
```

下面四个枚举决定服务端的行为，取值与 ROS 2 一致：

| 枚举 | 取值 | 服务端含义 |
|---|---|---|
| `GoalResponse` | `REJECT`(1) | 拒绝，不进入状态机 |
| `GoalResponse` | `ACCEPT_AND_EXECUTE`(2) | 接受并立即开始 |
| `GoalResponse` | `ACCEPT_AND_DEFER`(3) | 接受但延后，用于抢占 |
| `CancelResponse` | `REJECT`(1) / `ACCEPT`(2) | 拒绝或同意取消 |

服务端用 `SimpleActionServer<ActionT>` 实现。构造函数接收执行回调，目标与取消走两套机制：

| 成员 | 作用 |
|---|---|
| `execute_callback` | 构造时传入，每个目标执行一次 |
| `completion_callback` | 目标结束时调用，可空 |
| `SetGoalCallback(cb)` | 可选，自定义 `GoalResponse`；默认接受 |
| `IsCancelRequested()` | 客户端是否请求取消（内部看句柄的 `IsCanceling`） |
| `IsPreemptRequested()` | 是否有新目标在抢占 |
| `TerminatePendingGoal()` | 终止挂起目标 |
| `server_timeout` | 服务端等待执行回调的时限，默认 500 ms |

取消不需要额外注册回调：服务端发现句柄进入 `CANCELING` 后会调用 `handle->Canceled(result)`，
执行回调要做的只是尽快返回，让状态机能够收尾。

### 反馈的语义

反馈不是日志，而是**最新状态**：只保留最后一帧，慢消费者会丢中间帧。这是刻意设计——
导航的中间进度没有必要逐条重放，最新位置才是有用信息。

由此带来两个推论：反馈不能用于计数（需要统计次数时用结果里的累计字段）；反馈频率应低于
控制频率，以控制周期发布反馈会浪费带宽而不增加信息。

### 取消

取消是协作式的：客户端请求取消，服务端决定何时生效，并返回确认。取消确认的延迟是可测量的
指标，仓库基准给出同进程约 18 微秒、跨进程约 28 微秒的量级。

取消后服务端应当停止推进、清理资源、返回结果，并在结果中标记为已取消而不是失败。把取消
标记为失败会让上层误判为故障，触发不必要的重试。

### 吞吐与并发

动作的开销主要在三处：目标接受、反馈投递、结果返回。基准给出的量级：

| 指标 | 同进程 | 跨进程 |
|---|---|---|
| 目标到结果（20 毫秒作业） | 约 28 微秒 | 约 41 微秒 |
| 四客户端吞吐 | 约 46k 目标每秒 | 约 40k 目标每秒 |
| 反馈延迟 | 约 2 微秒 | 约 375 微秒 |

跨进程的反馈延迟明显更高，因为每帧都要经过共享内存与通知。需要高频反馈时，可以把反馈改为
独立通道，由可视化侧按需订阅。

### 使用指南

客户端持有目标句柄，通过它读取反馈与结果：

```cpp
auto client = node->CreateClient<NavigateAction>("/navigate");
auto goal = client->SendGoal(goal_msg);          // 目标提交
goal->OnFeedback([](const Feedback& fb) {        // 反馈回调
  // 更新进度显示
});
goal->OnResult([](const Result& r) {             // 结果回调
  // 判定成功、取消或失败
});
```

判断终结状态用句柄提供的方法，而不是自己比对数值：

```cpp
if (goal->IsSucceeded()) { /* 完成 */ }
if (goal->IsCanceled())  { /* 已取消 */ }
if (goal->IsAborted())   { /* 失败 */ }
```

服务端侧最小实现——执行回调里轮询取消，返回即结束：

```cpp
class Navigator {
 public:
  explicit Navigator(std::shared_ptr<autolink::Node> node) {
    server_ = std::make_shared<SimpleActionServer<NavigateAction>>(
        node, "/navigate", [this](GoalHandlePtr handle) { Execute(handle); });
  }

 private:
  void Execute(GoalHandlePtr handle) {
    while (!autolink::IsShutdown() && !server_->IsCancelRequested()) {
      // 推进一个控制周期，发布反馈
    }
  }

  std::shared_ptr<SimpleActionServer<NavigateAction>> server_;
};
```

排查动作问题时按状态读：停在 `ACCEPTED` 说明执行回调没有被触发；停在 `CANCELING` 说明
取消后没有收尾；直接 `ABORTED` 则要看结果里的错误码。

### 动作的失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 客户端一直等不到反馈 | 服务端没有发布或反馈通道无人订阅 | 检查 `IsServerActive()` 与执行回调 |
| 目标立刻 `REJECT` | 目标回调返回拒绝 | 检查前置条件（定位、地图、模式） |
| 第二个目标把第一个打断 | `ACCEPT_AND_DEFER` 抢占 | 属预期；需要串行时在应用层排队 |
| 取消后仍在动 | 执行循环没有检查取消 | 在循环里轮询 `IsPreemptRequested()` |
| 结果被判为失败但实际是取消 | 结果里写了错误码 | 取消路径应标记为 `CANCELED` |
| 反馈频率过高拖慢控制 | 以控制周期发反馈 | 降到 5–10 Hz |
