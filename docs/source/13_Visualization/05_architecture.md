# 架构设计

autoviz 是纯 C++ 桌面程序：Qt 管界面与事件循环，Ogre 管渲染，显示项（display）管「一种消息
怎么画」。真正决定它稳定性的不是分层，而是两个跨线程边界——回调到界面的消息队列，以及退出时
GLX 资源的销毁顺序。

![回调入队、界面取最新，以及六步关闭顺序](images/fig_autoviz_runtime.png)

上半部分三条泳道就是三个线程域：autolink 回调只产字节、只入队；界面线程每帧取一次最新；
绘制在 Ogre 的节拍上。下半部分六张卡是 `FrameSession::closeEvent` 里的真实次序，颠倒任何一步
都会在退出时崩溃。

## 数据流

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart TD
  R["autolink Reader 回调"] -->|push 原始字节| Q["MessageQueue"]
  Q -->|takeLatest| U["onUpdate：界面线程"]
  U --> PM["processMessage"]
  PM --> TF["TF 查询"]
  TF --> SG["场景图"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  classDef decision fill:#fff7ed,stroke:#d97706,stroke-width:1.5px,color:#1e293b
  classDef failure fill:#fef2f2,stroke:#dc2626,stroke-width:1.5px,color:#1e293b
  classDef external fill:#f5f3ff,stroke:#7c3aed,stroke-width:1.5px,color:#1e293b
  class SG entry
  class Q,U,PM process
  class TF data
  class R external
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

四个事实决定了它的行为：

| 事实 | 位置 | 后果 |
|---|---|---|
| 回调里不解析 | `ChannelDisplay::subscribeChannel` | 反序列化在界面线程，回调很快返回 |
| 队列有上限 | `MessageQueue::setMaxDepth` | 超限丢最旧的一条，不阻塞发布端 |
| 每帧只取最新 | `messageQueueDepth()` 缺省 1 | 延迟不随积压增长，但不保证每帧都画 |
| 显示项不加锁 | `laser_scan_display.cpp` 无 `mutex` | 处理必须始终在界面线程 |

第四条是设计前提，不是疏漏：正因为 `processMessage` 只被 `onUpdate` 调用，显示项才能直接改写
成员点集。往回调线程里加一次调用，就要自己补锁。

## 队列深度

深度由显示项自己声明，不是全局开关：

| 对象 | 深度 | 触发条件 |
|---|---|---|
| `ChannelDisplay` 缺省 | 1 | 只保留最新样本 |
| `PointCloud2Display` | 1 或 64 | `decay_time > 0` 时升到 64 |
| WS 桥接读端 | 50 | `AUTOLINK_PENDING_QUEUE_SIZE` 可改 |

深度 1 走 `takeLatest()`，一次只处理一条；深度大于 1 才 `while (pop())` 排空整个有界 FIFO。
点云把 `decay_time` 调大后画面会保留历史帧，代价是每帧要处理最多 64 条点云，内存与绘制量都
按停留时间线性增长。

`setAcceptIncoming(false)` 能整体拒绝入队，但**当前唯一调用点恒传 true**：

```cpp
// ui/frame_session_timers.cpp: syncOffscreenPause()
integration::MessageQueue::setAcceptIncoming(true);
if (offscreen) { setRenderingPaused(true); return; }
```

所以窗口最小化只停渲染，不停接收。文档里若写「暂停时丢弃消息」，与当前代码不符。

## 显示项生命周期

| 阶段 | 关键动作 | 失败表现 |
|---|---|---|
| 创建 | 按配置建显示项、订通道 | 通道名写错时每 30 帧重试一次 |
| 更新 | `onUpdate` 取队列、`processMessage` | TF 缺失时打一条 `TF missing` 并跳帧 |
| 禁用 | `setEnabled(false)`、退订 | 不禁用就拆场景会读到悬空指针 |
| 销毁 | 释放几何、纹理 | 漏释放时长时间运行内存持续上涨 |

第二行的重试节流是 `kSubscribeRetryFrames` 控制的：早期实现每帧都对无效通道调一次
`CreateReader`，界面会卡住。现在改成按帧计数重试。

## 关闭顺序

退出是本项目最容易崩的地方：Qt 会销毁 widget、Ogre 持有 GLX surface、驱动在进程结束时要卸载。
`closeEvent` 按固定六步拆：

| 步 | 动作 | 为什么必须在这一位 |
|---|---|---|
| 1 | `refresh_timer_.stop()` | 停掉定时器，避免拆到一半又有 onUpdate |
| 2 | 断开 dock → frame 的信号并 block | dock 的析构回调会访问已销毁的 frame 成员 |
| 3 | `detachDisplaysFromScene()` | 置空 `redraw_callback_`，禁用所有显示项 |
| 4 | `destroyRenderWindowInEntry(sync=true)` | 同步销毁；`deleteLater` 会把 GLX widget 留给 QObject 析构 |
| 5 | `RenderSystem::destroyInstance()` | 在 X11 还活着时卸 Ogre，避免驱动卸载期残留 GL |
| 6 | `manager->shutdown()` 后 `_exit(code)` | 跳过静态析构，绕开 GL 客户端库的 `__cxa_finalize` |

第 3 步两个空赋值看起来多余，作用是「断开同步重绘」：显示项被禁用时若仍触发
`request_redraw`，就会在拆场景的过程中重入渲染。

第 6 步用 `_exit` 而不是 `return`，注释里写了原因：干净清理后返回 `main` 仍会跑 GL 库的
静态析构，在部分驱动上 abort 或 SIGSEGV。代价是不跑 glog 的正常关闭，所以 `main` 里刻意没有
调 `ShutdownGoogleLogging`——它会和 glog 的静态析构竞争。

## 冒烟退出

CI 用 `AUTOVIZ_SMOKE_QUIT_MS` 定时关窗：

| 变量 | 行为 |
|---|---|
| `AUTOVIZ_SMOKE_QUIT_MS=2000` | 2 秒后调 `QWidget::close()`，走正常 `closeEvent` |
| 再等 1500 ms | `kSmokeTeardownGraceMs`，仍未退出就 `_exit(0)` 硬退 |

不用 `QCoreApplication::quit()`：它会触发 `closeAllWindows`，与 GLX 的 `hideChildren` 竞争。

## 扩展一个显示项

| 步骤 | 内容 | 漏掉的表现 |
|---|---|---|
| 1 | 继承 `Display` / `ChannelDisplay<ProtoT>` | — |
| 2 | 实现 `processMessage` 与 `reset` | 切换通道后残留上一路几何 |
| 3 | 在 `DisplayRegistry` 注册构造与默认配置 | 配置里写得出名字，界面上加不出来 |
| 4 | 在 `DisplayCatalog` 补显示名与消息类型 | 「添加显示项」列表里看不到 |

第 3 步是硬性要求：registry 是进程级单例，内置显示项在启动时静态注册，外部库则要靠导出
`autoviz_register_displays` 符号才能被加载。第 4 步只影响可发现性——不补也能通过配置文件手写类型
名加进去，只是面板里找不到。

一个最小的通道显示项骨架（以 `PoseStamped` 为例）：

```cpp
class MyPoseDisplay
    : public autoviz::display::ChannelDisplay<
          automsgs::msgs::geometry_msgs::PoseStamped> {
 public:
  explicit MyPoseDisplay(std::string channel)
      : ChannelDisplay("MyPose", std::move(channel),
                       "automsgs.msgs.geometry_msgs.PoseStamped") {}

 protected:
  void processMessage(
      const automsgs::msgs::geometry_msgs::PoseStamped& msg) override {
    cached_ = msg;          // 只缓存，不碰 Ogre
  }
  void onDraw(autoviz::rendering::SceneOverlay& scene) override {
    // 在界面线程用 cached_ 画箭头或坐标轴
  }

 private:
  automsgs::msgs::geometry_msgs::PoseStamped cached_;
};
```

`processMessage` 在界面线程被调用，但只做解析与缓存；所有绘制放进 `onDraw`，由 `VisualizationManager`
在 `draw()` 阶段统一调用。

## 与其他工具的接口

| 工具 | 接口 |
|---|---|
| 桥接 | 通道 ↔ WebSocket（远端 autoviz 或网页） |
| 录制 | 通道 → 文件 |
| 回放 | 文件 → 通道 |

三者让可视化脱离实时系统：录制一段、反复回放，是调显示项最省时间的方式，也不必担心现场
数据不可复现。

## 失效条件

| 条件 | 现象 |
|---|---|
| 在回调线程直接调 `processMessage` | 偶发花屏或崩溃，难复现 |
| `decay_time` 调大但没估内存 | 每帧处理 64 条点云，帧率骤降 |
| 关闭时用 `deleteLater` 销毁渲染窗口 | 退出瞬间 SIGSEGV |
| 通道名写错 | 界面无报错，只是永远空白 |
| 显示项注册了但没进 catalog | 「添加显示项」里找不到 |

前三条都与线程和生命周期有关，后两条与命名有关。五条都不会给出明确错误提示。

## 小结

autoviz 的架构是「一条有界队列 + 一个界面线程 + 一套有序销毁」。队列决定延迟与吞吐，
线程约束决定显示项能不能不加锁，销毁顺序决定退出会不会崩。扩展显示项时，注册与 catalog
是两件不同的事。

## 延伸阅读

- 显示项类型：[显示数据类型](03_data_types.md)
- 面板与配置： [配置](04_configuration.md)
- autoviz 使用： [autoviz](08_autoviz.md)

接下来读：[Foxglove 远程可视化](06_foxglove.md)。
