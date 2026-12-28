# 服务与动作

一次问答用服务，可取消的长任务用动作。需要回答用服务，需要流动用通道。

## 服务

服务是同步问答：客户端发请求，服务端返回响应，调用方等待或超时。适合查地图、切模式、请求重定位。

![一次服务往返与超时分支](images/fig_service_seq.svg)

超时只结束客户端等待，服务端已经开始的计算不会被打断。

```cpp
auto service = node->CreateService<QueryRequest, QueryResponse>(
    "/map/query",
    [](const std::shared_ptr<QueryRequest>& req,
       std::shared_ptr<QueryResponse>& res) {
      res->set_ok(true);
    });
auto client = node->CreateClient<QueryRequest, QueryResponse>("/map/query");
```

处理函数跑在分发线程上。长耗时改用 `CreateDeferredService`，稍后调用 `SendDeferredResponse`。超时之后的那次应答，客户端已经放弃。

| 情况 | 客户端 | 服务端 |
|---|---|---|
| 服务未就绪 | 立即失败或超时 | 无 |
| 处理超过超时 | 返回超时 | 继续执行，响应被丢弃 |
| 服务端退出 | 调用失败 | 无 |

proto3 默认值分不清「未设置」和「设为零」。需要区分时加显式状态字段。

```bash
autolink service list
autolink service info /map/query -a
autolink service call /map/query '{"cell_id": 3}' --type QueryRequest
```

命令行必须给出 `--type` 或 `--descriptor-set`。返回值打印为文本，便于脚本断言。

### 服务失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 调用一直超时 | 处理函数阻塞 | 缩短处理，或改延迟应答 |
| 找不到服务 | 名字不一致或未启动 | `service list` 对照 |
| 响应为空 | 未填字段 | 检查处理函数分支 |
| 并发调用互相等待 | 处理函数共享锁 | 缩小临界区 |

## 动作

导航到点、巡检、回充用动作：过程中有反馈，可取消，结果与目标分离。状态取值与 ROS 2 的 `action_msgs/GoalStatus` 一致。

![动作目标状态机：从 ACCEPTED 走到终态，CANCELING 是唯一中间态](images/fig_action_states.svg)

| 状态 | 值 | 含义 |
|---|---|---|
| `ACCEPTED` | 1 | 已接受，尚未推进 |
| `EXECUTING` | 2 | 正在推进并发布反馈 |
| `CANCELING` | 3 | 已同意取消，正在收尾 |
| `SUCCEEDED` | 4 | 正常完成 |
| `CANCELED` | 5 | 按请求取消 |
| `ABORTED` | 6 | 执行失败 |

没拿到终结状态前，不要假设成功。反馈只保留最新一帧，不能用来计数。

```mermaid
%%{init: {'sequence': {'actorMargin': 30, 'messageMargin': 26, 'mirrorActors': false}}}%%
sequenceDiagram
  participant C as 调用方
  participant S as 服务端
  C->>S: goal
  alt 拒绝
    S-->>C: GoalResponse(REJECT)
  else 接受
    S-->>C: GoalResponse(ACCEPT_AND_EXECUTE)
    loop 执行期间
      S-->>C: feedback
    end
    S-->>C: result
  end
```

服务端用 `SimpleActionServer<ActionT>`。执行回调里轮询 `IsCancelRequested()`，取消后标记 `CANCELED`，不要写成失败。

## 使用指南

```cpp
auto client = node->CreateClient<NavigateAction>("/navigate");
auto goal = client->SendGoal(goal_msg);
if (goal->IsSucceeded()) { /* 完成 */ }
if (goal->IsCanceled())  { /* 已取消 */ }
if (goal->IsAborted())   { /* 失败 */ }
```

停在 `ACCEPTED` 说明执行回调没被触发；停在 `CANCELING` 说明取消后没有收尾；直接 `ABORTED` 看结果错误码。

## 失败模式

| 现象 | 原因 | 处理 |
|---|---|---|
| 一直等不到反馈 | 服务端没发布反馈 | 查 `IsServerActive()` 与执行回调 |
| 目标立刻 `REJECT` | 前置条件不满足 | 查定位、地图、模式 |
| 第二个目标打断第一个 | `ACCEPT_AND_DEFER` 抢占 | 需要串行时在应用层排队 |
| 取消后仍在动 | 循环没检查取消 | 轮询 `IsCancelRequested()` |
| 反馈拖慢控制 | 按控制周期发反馈 | 降到 5–10 Hz |

下一步：[参数与日志](04_runtime_log.md)。
