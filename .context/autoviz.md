# Autoviz Context（本次会话结论）

> 范围：Camera 无法显示全部画面、Image / Camera 2D 窗口分流、Overlay 纹理 stride；HUD / Float、Teleop 映射、栅格配色与点云降采样约束；`RemoteBridgeClient` 对齐 Autolink `autolink.websocket.v1`。  
> 构建环境：Docker `SpaceHero` · Qt **6.2.4** · `/workspace/autonomy/build/autonomy`。  
> 产物：`libautoviz.so` · `bin/autoviz`（需 **重启 Autoviz** 才加载新库）。  
> 日期：2026-11-30（问题与修复）/ 2026-12-10（本 Context 归档）/ 2026-12-23（远程 Bridge 客户端补齐）。

---

## 1. 目标与结论

| 现象 | 结论 |
|------|------|
| 「不能显示 Camera 的全部图片」 | **不是** Habitat 裁切，也不是 Image 面板 letterbox。Camera display 没有独立 2D 窗口，解码帧被广播到 **所有** Image 面板，后到的相机盖掉前面的。 |
| 多路 RGB / chase / semantic 只能看到一路 | 同上。每路 Camera 应有自己的 ImageDisplayDock。 |
| OverlayCamera 右侧 / 底部缺一块 | Ogre 纹理 `rowPitch` 大于 `width`，QImage 按 `width×4` 包缓冲，画面错位剪切。 |
| Teleop 标题栏只有齿轮 / 拆分 / 关闭 | 运行中的是旧 `libautoviz.so`（Qt 6.4 门槛把包跳过）；HUD / Float 已做成一等标题按钮。 |
| Teleop 能转、不能前进后退 | HUD Dual + royal_style 仅中心旋钮出 `linear.x`；外圈三角形在拖窗口；WASD 只在 Arcade。**已诊断，未改代码。** |

**一句话**：Camera 与 Image 一样拥有按 display 名绑定的 2D 窗口；Image 面板只收同 topic 的帧；Overlay 按 GPU pitch 写纹理。

---

## 2. 会话硬约束（勿回退）

这些是整条 Autoviz 会话里反复确认的产品约束，后续改动必须遵守。

| 约束 | 含义 |
|------|------|
| Autoviz **不依赖** autonomy 做导航面板 | 导航 UI 不得链业务域 |
| 无 Foxglove | 不引入 Foxglove 运行时 |
| Action 名硬编码 | 不从 YAML 动态拼 action |
| 无 yaml-cpp | 配置走现有 JSON / protobuf 路径 |
| 禁止 GUI 阻塞 `WaitForActionServer` | 标题栏 / Teleop 不得卡死事件循环 |
| Occupancy 配色对齐 ROS / RViz | free **白** · occupied **黑** · unknown **青灰** `0x708986`；Color Scheme 用 **`map`**，不要用 `costmap` |
| 点云不降采样 | Autosim `depth_points_stride: 1`；lidar 保持 32×360 |
| HUD 浮在 Autoviz 面板之上 | 仅 Autoviz 前台时 Stay-On-Top；Autoviz 到后台不得盖住别的应用 |
| Qt 下限 **6.2** | SpaceHero 是 6.2.4；不要再把整包要求抬回 6.4 |
| 远程 Bridge 走 Autolink 协议 | `RemoteBridgeClient` 对接 `autolink_bridge`；**不要**与内嵌 `ws_server` 混用，**不要**引入 Foxglove 运行时 |

---

## 3. Camera / Image 数据流（最终）

```text
sensor_msgs/Image  (Autolink SHM)
        │
        ├─ Image display  ──decode──► image_updated(name, QImage)
        │                                      │
        └─ Camera display ─┬─decode────────────┤
                           │                   │
                           └─3D：视锥 + 远平面纹理
                                               ▼
                    FramePanels::updateImageDisplayWindowFrame
                                               │
                    ┌──────────────────────────┼──────────────────────────┐
                    ▼                          ▼                          ▼
         ImageDisplayDock            ImageDisplayDock              ImageDock
         (按 display 名)             (Camera 也有一份)         仅 channel 相同才 setFrame
         完整 letterbox 整帧          完整 letterbox 整帧         面板自己的订阅仍生效
```

### 3.1 修复前（错误）

```text
image_updated
    → 所有可见 ImageDock.setFrameFromDisplay(同一张图)
    → Camera 没有独立 2D 窗口
    → 多路相机互相覆盖  →  「看不到全部图片」
```

`syncImageDisplayWindows()` 只认 `typeId() == "Image"`。Camera 勾上后只在 3D 画视锥，2D 被塞进每一个 Image 面板。

### 3.2 修复后（正确）

| 规则 | 行为 |
|------|------|
| `IsAssociatedImageViewer` | `typeId` 为 **`Image` 或 `Camera`** 都开独立 2D dock |
| Dock 主键 | display **名字**（RViz associated-widget） |
| Image 面板转发 | **仅当** `panel.config().image_channel == display.channel()` |
| Image 面板自己的订阅 | 仍按 Settings 里的 topic 解码，不被别的 Camera 抢走 |
| 关闭 2D dock | 同步 uncheck 对应 Image / Camera display |

关闭 dock 时 `disableImageDisplayByName` 同样处理 Camera，不会只关 Image、留下幽灵 Camera。

---

## 4. Overlay 纹理 stride

`OverlayObject::ScopedPixelBuffer::getQImage` 把 Ogre `HardwarePixelBuffer` 包成 `QImage` 给 OverlayCamera / OverlayImage 画。

GPU 纹理行距 `pixel_box.rowPitch` **可以大于** 图像宽度（对齐 / POT 填充）。

| | 错误 | 正确 |
|--|------|------|
| `bytesPerLine` | `width * 4` | `rowPitch * bytes_per_pixel` |
| `memset` 范围 | `width * height * 4` | `rowPitch * height * bytes_per_pixel` |
| 观感 | 行错位，右下被「裁掉」 | 整帧贴在 overlay 上 |

`QImage` 必须带第四个参数 `bytesPerLine`，不能用「紧密打包」构造。

---

## 5. Image 面板本身怎么画整帧

`ImageViewWidget` **已经**按 contain / letterbox 缩放，不是问题源。

```text
fit_scale = min(widget_w / image_w, widget_h / image_h)
draw_rect 居中 + pan / zoom
```

- `std::min` → 整图可见，可能有边条  
- 若改成 `std::max`（cover）才会裁切  

分析工具条叠在画面底部（`AlignBottom` + `raise`），默认隐藏，不裁像素。

解码：`imageFromProto` 按 `step` 逐行拷；数据比 `height * step` 短时 **下方变黑**。Habitat 默认 640×480 rgb8 ≈ 0.9 MB，落在 Autolink 1 MB SHM 档，不是本次根因。RGBA 已在 `Messages.encode_image` 里剥成 rgb8。

---

## 6. 同会话其它 Autoviz 项

### 6.1 Qt 6.2 才能在 SpaceHero 编过

| 项 | 处理 |
|----|------|
| CMake | 要求从 6.4 降到 **6.2**；缺 Qt 或 &lt; 6.2 才 skip 整包 |
| `QWebSocketHandshakeOptions` | 仅 Qt ≥ 6.4 |
| `QWebSocket::subprotocol()` | `#if QT_VERSION >= 6.4`；6.2 走 `Sec-WebSocket-Protocol` 头 |

旧症状：superbuild 跳过 Autoviz，磁盘上残留 11-09 的 `libautoviz.so`（~19 MB），标题栏没有 HUD / Float。

### 6.2 HUD / Float 标题按钮

`CreatePanelTitleBarTools` → `PanelTitleBarOptions`：

- `show_hud` / `show_float` 一等选项  
- 图标：`:/autoviz/icons/panel/{hud,float}`  
- 位置：设置按钮之后  

Teleop HUD：无父 `Qt::Tool` 圆盘；**仅 Autoviz 处于前台** 时 Stay-On-Top。Image / 3D 用 `intentionalFloat` + `attachIntentionalFloatShell`。

### 6.3 Teleop 前进后退（诊断，未改代码）

| 假设 | 机制 |
|------|------|
| HUD Dual | 隐藏 Turn 杆；留下的 Move 杆 X 是 **strafe**（`linear.y`），差速车忽略 |
| `royal_style` | 只有中心旋钮（`kKnobRatio * 1.85`）出速度；外圈方向三角 `event->ignore()` → HUD 拖窗口 |
| WASD | 只在 Arcade 生效；默认 Dual 时键盘前后无效，右转杆仍能偏航 |
| Autosim 备选 | `constrain_motion` / 错误 `floor_y` 的 `try_step` 否决平移、允许原地 yaw |

`composeTwist`：`linear.x = -linear_y_ * max_linear`，`linear.y` 为侧移。Autosim `parse_command_velocity` 只用 `(linear.x, angular.z)`。

**拟改（未落地）**：HUD Dual 用单杆 Arcade；整盘可推（去掉 knob-only）；HUD 窗口仅右键拖；Dual 下 WASD：W/S→线速度、A/D→偏航。

### 6.4 点云与 Occupancy（显示侧）

- 点云：不要在 Autoviz 再抽稀；源头见 Autosim `habitat.yaml` `depth_points_stride: 1`  
- Occupancy：Color Scheme = **`map`**。`costmap` 下 free=`0` 透明，地图像被挖空。语义与配色见 `.context/autosim.md`

---

## 7. 关键文件

| 路径 | 职责 |
|------|------|
| `autoviz/ui/frame.cpp` | `image_updated` 只进 `updateImageDisplayWindowFrame`，不再广播所有 ImageDock |
| `autoviz/ui/frame_panels.cpp` | `IsAssociatedImageViewer`；Camera 也建 2D dock；按 channel 转发 |
| `autoviz/ui/frame_panels.hpp` | `syncImageDisplayWindows` 文档（Image **或** Camera） |
| `autoviz/plugins/displays/camera/camera_display.{hpp,cpp}` | 3D 视锥 + `image_updated`；`typeId() == "Camera"` |
| `autoviz/plugins/displays/image/image_display.cpp` | 2D Image display 解码 |
| `autoviz/plugins/displays/image/image_utils.cpp` | `imageFromProto`（rgb8 / 深度上色） |
| `autoviz/plugins/displays/common/overlay_object.cpp` | Overlay `QImage` 使用 `rowPitch` |
| `autoviz/plugins/displays/overlay/overlay_camera_display.cpp` | 3D 视口内相机小窗 |
| `autoviz/ui/image/image_view_widget.cpp` | letterbox `fit_scale`、整帧 `drawImage` |
| `autoviz/ui/image/image_panel.cpp` | 面板订阅、`setFrameFromDisplay`、overlay composite |
| `autoviz/ui/panel/title_tools.{hpp,cpp}` | HUD / Float 标题按钮 |
| `autoviz/CMakeLists.txt` | Qt ≥ 6.2 |
| `autoviz/bridge/remote_bridge_client.{hpp,cpp}` | Autolink WebSocket 客户端；Qt 6.2 握手回退 |
| `autoviz/ui/frame_chrome.cpp` | Bridge 诊断（计数、频道、限频、服务调用事件） |
| `autoviz/ui/service/remote_parameters_dialog.cpp` | 参数过滤、Watch selected / Watch all |
| `autoviz/test/core/remote_bridge_client_test.cpp` | `autolink.websocket.v1` 双通道夹具 |
| `autoviz/docs/architecture/remote-bridge.md` | 客户端协议对照（对外文档） |

---

## 8. 验证清单

```bash
# SpaceHero 内编译
cmake --build /workspace/autonomy/build/autonomy --target autoviz autoviz_app -j32

# 必须重启 Autoviz，否则仍加载旧 .so
```

现场检查：

1. Displays 勾上 **Camera**（例如 `/camera/rgb/image_raw`）→ 左侧出现独立 2D 窗口，**整帧 letterbox**，不是只剩一角。  
2. 再勾第二路 Camera（chase / semantic）→ **两扇窗口各画各的**，互不覆盖。  
3. 已有 Image 面板订了 chase 时，RGB Camera **不得**把 chase 面板刷成 RGB。  
4. OverlayCamera：画面不斜切、右下不缺。  
5. Teleop 标题栏在设置按钮后有 **HUD**、**Float** 图标（需新 `libautoviz.so`）。  
6. Map 面板 Color Scheme = `map`：白房间 + 黑障碍。

---

## 9. 勿回归清单

1. **不要**把 `image_updated` 再广播给所有可见 `ImageDock`。  
2. **不要**让 `syncImageDisplayWindows` 只认 `typeId == "Image"`。  
3. **不要**用无 `bytesPerLine` 的 `QImage(bits, w, h, Format_ARGB32)` 包 Ogre 纹理。  
4. **不要**把 ImageView `fit_scale` 改成 `std::max`（cover 会裁图）。  
5. **不要**把 Qt 下限抬回 6.4（SpaceHero 会再次 skip 整包）。  
6. **不要**让 HUD overlay 在 Autoviz 后台仍 Stay-On-Top。  
7. **不要**在 Autoviz 对深度点云 / 激光再做 stride 抽稀。  
8. **不要**用 costmap scheme 看 GT `/map`。  
9. **不要**把 `RemoteBridgeClient` 接到内嵌 `ws_server` 协议。  
10. **不要**在无 `clientPublishAck` 时改回 JSON `publish` + Base64。  
11. **不要**对 SpaceHero 超项目执行 cmake 重新配置（OMPL 缺失会使 `BUILD_AUTOVIZ` 被关掉）。改 `.cpp` 后按 `flags.make` / `link.txt` 编译。

---

## 10. 话题与 Display 速查

| 话题 | 典型 Display | 2D 窗口 |
|------|----------------|---------|
| `/camera/rgb/image_raw` | Camera 或 Image | Camera / Image 各一扇，互不抢 |
| `/camera/chase/image_raw` | 同上 | 同上 |
| `/camera/semantic/image_raw` | 同上 | 同上 |
| `/camera/depth/image_raw` | Image（turbo 深度色） | Image 面板 |
| `/camera/camera_info` | Camera 的 `camera_info_channel` | 只服务 3D 视锥 |
| OverlayCamera | 3D 视口角上贴图 | 不是 mosaic 面板 |

Camera display 属性：`camera_info_channel`、`near_distance`（默认 0.2）、`far_distance`（默认 3.0）、视锥颜色。远平面用 `addTexturedQuad` 贴完整 `QImage`。

---

## 11. 未完成（回到 Teleop 时）

前进后退修复 **尚未提交**。落地时按 §6.3：

- HUD Dual → 单杆 Arcade，信号在 `hud_mode_` 下也要发  
- 去掉 `royal_style` 仅旋钮可推  
- HUD 移动改为仅右键拖  
- Dual 下 WASD：W/S 线速度、A/D 偏航  

Autosim `constrain_motion` 若仍否决平移，再查 navmesh `floor_y` / `try_step`（见 `.context/autosim.md`）。

---

## 12. 远程 Autolink Bridge 客户端（2026-12-23）

对外文档：[autoviz/docs/architecture/remote-bridge.md](../autoviz/docs/architecture/remote-bridge.md)。服务端：[autolink/docs/source/tools/bridge.md](../autolink/docs/source/tools/bridge.md)。

### 12.1 结论

`RemoteBridgeClient` 覆盖 Autoviz 所需及协议可选路径，按 `serverInfo.capabilities` 启用。内嵌 `ws_server` / `ws_bridge` 为另一套简化协议。

| 操作 | 实现要点 |
|------|----------|
| 订阅 / 退订 | `minIntervalMs`、`latestOnly`、`maxPayloadBytes`；JSON 频道可请求 protobuf；`unsubscribe` 带 `id`，忽略 `unsubscribeResult` |
| 服务 | 面板走二进制 opcode `0x02`；`callServiceJson` 使用服务 **名** + `encoding: json` + `value`；失败匹配 `serviceCallFailure`；`listServices` 分页；`serviceCallEvents` |
| 发布 | 有 Ack：`0x03` / `0x04`，等 `publishResult`。无 Ack：`0x01`，发送后完成本地发布。RawMessage + `clientPublishRaw` → `encoding: raw`，无 schema |
| 参数 | `getParameters` 可选 `parameterNames`（最多 64）；Watch all = 空名列表；重连恢复监听 |
| 资源 | 二进制 `fetchAsset`；`fetchAssetJson`（Base64）；`probeAsset`（`metadataOnly`）；有 `assetMetadata` 时分片下载先探测元数据 |
| 图 / 诊断 / 时钟 | 增量、断档 resync、`connectionGraphPages`；`getChannelDiagnostics`；opcode `0x02` 时钟 |

### 12.2 界面

| 入口 | 行为 |
|------|------|
| Bridge → Diagnostics | 计数刷新；频道诊断；`minIntervalMs`；服务调用事件日志；关闭窗口取消事件订阅 |
| Bridge → Remote parameters | 逗号分隔名过滤；Watch selected 与 Watch all 互斥 |
| Service | 仍为二进制 protobuf 调用；刷新走 `refreshServiceCatalog` |
| Publish | protobuf；类型为 `autolink.message.RawMessage` 时走 raw |

### 12.3 构建与测试

SpaceHero **不要**对 `/workspace/autonomy/build/autonomy` 执行 cmake 重新配置（OMPL `/usr/include/ompl-1.5` 缺失会关掉 `BUILD_AUTOVIZ`）。按 `autoviz/CMakeFiles/autoviz.dir/flags.make` 与 `link.txt` 编译 `.cpp` 并链接。

```bash
QT_QPA_PLATFORM=offscreen ./bin/autoviz_remote_bridge_client_test
```

夹具两轮：pass 0 开放 Ack、Schema、Raw、assetMetadata、services 等；pass 1 为精简能力集。`cannot find [automsgs.msgs.autoviz.test.Alternative] descriptor` 日志可忽略。修改库后须重启 Autoviz。
