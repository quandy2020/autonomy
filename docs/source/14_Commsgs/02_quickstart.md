# 快速开始

目标：新增一条消息、重新生成代码、让它在通道上跑起来。前两步只动 proto，第三步才是业务代码。

![三步、三条发布 API、三问验证](images/fig_new_message.png)

上半是三步，中间是三条发布 API（参数类型各不相同，混用会编译失败），下半是验证的三个问题。

## 前置条件

| 条件 | 为什么需要 |
|---|---|
| 知道这条数据归哪个分组 | 分组决定目录与包名，选错后引用路径全要改 |
| 构建能跑通一次 | `protoc` 由构建提供，生成步骤依赖它 |
| 有一个能重新编译的最小目标 | 只改 proto 不重编，通道上拿到的还是旧结构 |

## 第一步：定归属

| 数据 | 分组 |
|---|---|
| 位姿与变换 | `geometry_msgs` |
| 相机、激光、点云、IMU | `sensor_msgs` |
| 路径与里程计 | `nav_msgs` |
| 占据栅格、栅格地图、八叉树 | `map_msgs` |
| 控制状态 | `control_msgs` |
| 动作与服务定义 | `automsgs/proto/rpcs/` 或 `proto/actions/` |

拿不准时先搜同名语义是否已存在。重复定义比归属错误代价更高——两个同义消息会让下游各接一半。

## 第二步：写定义

```protobuf
syntax = "proto3";
package automsgs.msgs.example_msgs;

import "automsgs/msgs/std_msgs/header.proto";

message ExampleStatus {
  // 时间与坐标系：凡是要对齐的数据都该带
  automsgs.msgs.std_msgs.Header header = 1;
  // 状态码
  uint32 code = 2;
}
```

三条约定：

| 约定 | 原因 |
|---|---|
| 需要时间/坐标系就用 `Header` | 自己造 `uint64 stamp_ns` + `string frame_id` 下游不认 |
| 编号从 1 开始且不复用 | 删字段要 `reserved`，复用会让老数据被解成新含义 |
| 单位写进注释 | `float` 没有单位，读代码的人只能猜 |

## 第三步：生成与引用

重新构建会生成 C++ 头文件，命名空间来自 `package`：

```text
package automsgs.msgs.example_msgs;
        ↓
automsgs::msgs::example_msgs
```

`package` 与目录不一致时，编译期能找到文件但链接不到符号。

## 发布

`Writer` 提供三条 API，参数类型不同：

| API | 参数 | 语义 |
|---|---|---|
| `Write(const MessageT&)` | 消息引用 | 拷贝一次，最省事 |
| `Write(const std::shared_ptr<MessageT>&)` | 共享指针 | 不复制对象 |
| `Publish(transport::LoanedMessage<MessageT>&&)` | 借出的缓冲 | 零拷贝，需先 `AcquireMessage()` |

最常用的是第一条：

```cpp
auto writer = node->CreateWriter<automsgs::msgs::example_msgs::ExampleStatus>(
    "/example/status");

automsgs::msgs::example_msgs::ExampleStatus msg;
msg.mutable_header()->mutable_stamp()->set_sec(now_sec);
msg.mutable_header()->set_frame_id("map");
msg.set_code(0);
writer->Write(msg);
```

:::{warning}
**`AcquireMessage()` 与 `Publish()` 的指针类型不同。** `AcquireMessage()` 返回 `shared_ptr<MessageT>`，而 `Publish()` 要的是
`transport::LoanedMessage<MessageT>&&`。把 `shared_ptr` 直接传给 `Publish` **编译不过**——这不是
运行期问题，是类型不匹配。

要零拷贝，走借出路径：先 `AcquireMessage()` 拿缓冲，填好后 `Publish(std::move(loan))`。两套指针
不能混用，具体类型跟着 `transmitter_->AcquireMessage` 填的那个 loaned 对象走。
:::

## 验证三问

| 顺序 | 命令 | 问什么 |
|---|---|---|
| 1 | `autolink channel list -v` | 名字与类型是否都在 |
| 2 | `autolink channel hz /example/status` | 有没有人在写 |
| 3 | `autolink channel echo /example/status --once` | 字段值对不对 |

顺序不能反：没有名字就不用查频率，没有频率就不用看内容。

## 失败模式

| 现象 | 原因 | 判据 |
|---|---|---|
| 编译找不到头文件 | 没重建 | 生成目录里有没有 `*.pb.h` |
| 链接报未定义符号 | `package` 与目录不一致 | 生成的命名空间对不对 |
| `channel list` 里没有 | 写端没建成功 | 看 `CreateWriter` 的返回值 |
| 有通道但 `hz` 为 0 | `Write` 没被调用 | 打断点或看日志 |
| 字段全为默认 | 忘了 setter | `echo` 一看便知 |
| `Publish` 编译报错 | 传了 `shared_ptr` | 改用 `Write` 或先 `AcquireMessage` |

## 小结

新增消息分三步：定归属、写定义（带 `Header`、编号不复用）、重建并引用。发布有三条 API，参数
类型不同，最常用 `Write(const MessageT&)`。验证按「名字 → 频率 → 内容」三问。

## 延伸阅读

- 四类定义怎么选：[使用指南](04_usage.md)
- 字段与编号规则： [消息模型](03_schema.md)
- 通道排查：[通信问题](../19_FAQs/06_autolink.md)
