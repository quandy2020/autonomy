# 通信问题

通信层的问题分两类：数据不通、数据不对。判断的关键是先搞清通道的身份由什么决定——**只有名字**。
类型是声明，不参与绑定。

![五条命令各自的证明边界](images/fig_link_faq_checks.png)

左列是 `autolink channel` 的五个子命令，中间是它能证明的，右边是它证明不了的。读这张表的顺序
是自上而下：先用 `list` 确认名字存在，再用 `info` 看两端在不在，最后才用 `hz` / `echo` 看有没有
在跑、内容对不对。

## 通道身份：名字 + id

建读端或写端时，`NodeChannelImpl::FillInAttr` 做三件事：

```cpp
attr->set_channel_name(GlobalData::CanonicalChannelName(attr->channel_name()));
auto channel_id = GlobalData::RegisterChannel(attr->channel_name());
attr->set_channel_id(channel_id);
if (attr->message_type().empty()) {
    attr->set_message_type(message::MessageType<MessageT>());
}
```

名字先被规范化，再注册成 `channel_id`；`message_type` 只是顺带填一个声明值。**绑定用的是
`channel_id`，不是类型。** 所以把读端的模板参数写错，通道照样连上，只是收到的字节解不出正确的对象。

## 数据不通

| 现象 | 先跑 | 原因 |
|---|---|---|
| 列表里没有这个通道 | `autolink channel list` | 写端没建 Writer，或进程没起 |
| 有通道、`info` 里 Subscribers (0) | `autolink channel info <名>` | 订阅端名字拼错 |
| 两端都在、`hz` 迟迟不打印 | `autolink channel hz <名>` | 写端逻辑分支没走到 |
| 两端都在、`hz` 正常 | — | 通了，问题在下游 |

第二条要按 `info` 的实际输出读：它打印 `Publishers (n)` 与 `Subscribers (m)`，以及每个角色的
`roleid` / `hostname` / `processid` / `nodename` / `msgtype`。数量比类型先看——没有订阅者，类型再对
也没用。

## 类型不匹配会怎样

这是最容易被文档误导的一处。实时通道里没有任何一方校验类型：

| 场景 | 实际行为 |
|---|---|
| 读端模板参数写错 | 绑定成功，反序列化失败或字段错位 |
| 写端声明类型与消息体不符 | `info` 里能看到不一致，但投递照常 |
| 录制时类型不符 | `AERROR` + 写入返回 false |

唯一的硬校验在录制器：

```cpp
if (MessageT::descriptor()->full_name() != message_type) {
    AERROR << "Message type is invalid, expect: " << message_type
           << ", actual: " << message::GetMessageName<MessageT>();
    return false;
}
```

所以「名字对了、类型不同就收不到」是错的。真实症状是**收到了但解析不出来**：autoviz 那边表现为
面板一直空白（`parse_failed_` 置位，`processMessage` 不被调用），自定义节点那边表现为字段全默认。

## 数据不对

| 现象 | 原因 | 处理 |
|---|---|---|
| 频率偏低 | 回调被拖慢 | 查回调耗时 |
| 内容跳变 | 多写者 | 查是否重复启动 |
| 时间戳重复 | 精度丢失 | 用纳秒整数 |
| 只有第一帧正常 | 队列深度为 1 | 这是设计行为，见可视化架构 |

第二条在同机多进程部署里常见：同一个 DAG 被启动两次，两个写者交替写同一个通道。`info` 的
`Publishers` 数量会直接暴露它。

## 跨进程

| 现象 | 原因 | 处理 |
|---|---|---|
| 同进程正常、跨进程异常 | 不在同一个 IPC / 域 | 对齐 `AUTOLINK_DOMAIN_ID` 与 `--ipc` |
| 大包失败、小包正常 | `/dev/shm` 容量不足 | 提高 shm 上限 |

第二项在容器里默认就会踩到：`docker/run_autonomy.py` 不传 `--ipc`，容器拿到的是私有 IPC 与
64 MB `/dev/shm`。详见[容器问题](05_docker.md)。

## 排查顺序

| 命令 | 看什么 |
|---|---|
| `autolink list` | 名字 |
| `autolink info` | 两端 |
| `autolink hz` | 在写 |
| `autolink echo` | 内容 |

四步各自回答一个问题，不重叠：`list` 答「名字在不在」，`info` 答「两端在不在」，`hz` 答「有没有在写」，
`echo` 答「写的是什么」。跳步会把「没有订阅者」误判成「没有数据」。

## 常见误判

| 误判 | 事实 |
|---|---|
| 通道等于话题 | 是同机共享内存的通道，跨机才走 RTPS |
| 有数据就是正常 | 频率、字段、时间戳都要看 |
| 丢帧是网络问题 | 同机不走网络 |
| 类型不符会收不到 | 会收到，只是解析不出来 |
| 通了就说明下游在消费 | `hz` 只反映写入端 |

## 小结

通道身份由名字决定，类型只是声明。排查按 `list → info → hz → echo` 四步，每步一个问题。类型
不一致的症状是「收到但解析失败」，只有录制器会明确报错。

## 延伸阅读

- 通道与运行时：[通信架构](../03_Communication/01_architecture.md)
- 队列与显示： [autoviz 架构](../13_Visualization/05_architecture.md)
- 容器 IPC：[容器问题](05_docker.md)

接下来读：[导航问题](07_navigation.md)。
