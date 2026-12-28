# 使用指南

四类定义的差别在谁承载它、能表达什么语义。要不要应答、过程要不要可见，决定选哪一类。

![四类定义、代码入口与语义](images/fig_four_definitions.png)

## 四类对照

| 类别 | 标识 | 代码入口 | 语义 |
|---|---|---|---|
| `msgs` | 通道名 | `CreateWriter<T>` / `CreateReader<T>` | 单向，无应答 |
| `srvs` | 服务名 | `CreateService` / `CreateClient` | 一问一答，同步 |
| `actions` | 动作名 | action client + server | 目标 + 多次反馈 + 结果 |
| `rpcs` | gRPC 服务 | 生成的桩 | 跨网络，对外契约 |

## 消息

```cpp
auto reader = node->CreateReader<automsgs::msgs::nav_msgs::Path>(
    "/plan",
    [](const std::shared_ptr<automsgs::msgs::nav_msgs::Path>& msg) {});
```

绑定只看通道名，`message_type` 是声明。读端模板参数写错，通道照样连上，收到的是解析失败或字段错位。

用 `autolink channel info /plan` 看两端 `msgtype` 是否一致，再用 `autolink channel echo /plan --once` 解一帧。

## 服务

请求与响应都是 protobuf。服务名写错的表现是永远超时，不是立即报错。

## 动作

| 部分 | 通道 | 频次 |
|---|---|---|
| 目标 | `<action_name>` | 一次 |
| 反馈 | `<action_name>/feedback` | 多次 |
| 结果 | `<action_name>/result` | 一次 |

反馈队列深度有限，中间帧可能被丢弃。不要用反馈精确统计次数。

## 远程调用

定义在 `rpcs/`，传输是 gRPC，使用方是云端或上位机。加字段兼容，改语义不兼容。

## 引用规则

| 规则 | 原因 |
|---|---|
| 只引用生成的头文件 | 不手写重复结构 |
| 命名空间与 `package` 一致 | 否则链接失败 |
| 不在公共头里暴露内部消息 | 减少耦合 |

## 怎么选

| 需求 | 选择 |
|---|---|
| 单向广播、状态流 | `msgs` |
| 有明确答案、很快返回 | `srvs` |
| 有过程与进度、可能被取消 | `actions` |
| 跨机器、跨团队 | `rpcs` |

## 失败模式

| 现象 | 原因 | 判据 |
|---|---|---|
| 通道有数据但解析失败 | 两端类型不同 | `channel info` 比对 `msgtype` |
| 服务调用总是超时 | 服务名写错或未注册 | 换一个已知服务名对照 |
| 动作收不到反馈 | 反馈通道没接上 | 看 `<action>/feedback` 有没有频率 |
| 远程调用缺方法 | 定义改了但没重新生成桩 | 比对 `.proto` 与生成文件时间 |
| 反馈帧数比预期少 | 队列丢弃中间帧 | 同时刻的 `hz` 与事件计数对比 |

下一步：[消息体系架构](05_architecture.md)。
