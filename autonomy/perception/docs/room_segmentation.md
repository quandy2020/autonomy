# 房间分割地图结构服务（纯 C++）

`perception/room_segmentation/` 从占据栅格提取结构墙与房间：

- 纯 C++17，不依赖 ROS/ROS2，不包含 Python；
- 通过 AutoLink Service 对外提供请求/响应；
- 请求使用 `automsgs.msgs.map_msgs.OccupancyGrid`；
- 响应使用 `automsgs.msgs.map_msgs.GridMap`，不新增自定义消息。

## 消息契约

响应 `GridMap` 包含两层 float 数据，尺寸与请求栅格一致：

| 层 | 取值 | 含义 |
|---|---|---|
| `clean_occupancy` | `-1 / 0 / 100` | 未知 / 空闲 / 结构墙 |
| `room_id` | `0..N` | 0 表示非房间，1..N 为房间编号 |

`info.resolution`、`info.length_x/y`、`info.pose` 复制请求地图几何。
房间面积可由 `room_id` 像素数乘分辨率平方重建，不需要额外消息。

## 构建

```bash
docker exec -it SpaceHero bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy
```

产物：

- `perception_room_segmentation`：算法库；
- `autonomy.perception_room_segmentation`：AutoLink 服务进程；
- `perception_room_segmentation_client`：验证客户端（PGM 输入，PGM/PPM 输出）；
- `autonomy.perception.room_segmentation_test`：算法与 AutoLink 往返测试（需开启
  `BUILD_TESTING`）。

## 运行

```bash
source /workspace/autonomy/install/setup.bash
autonomy.perception_room_segmentation --service /perception/room_segmentation/process_map
```

另开终端调用：

```bash
perception_room_segmentation_client \
  --map autonomy/perception/room_segmentation/maps/simona-house.yaml \
  --service /perception/room_segmentation/process_map \
  --out-dir /tmp/room_segmentation
```

输出：

| 文件 | 说明 |
|---|---|
| `clean_map.pgm` | 仅保留结构墙的占据栅格 |
| `rooms.pgm` | 房间编号栅格 |
| `overlay.ppm` | 原图 + 去除杂波 + 房间着色 |

## 算法

1. 按 `-1 / 0..19 / >=65` 划分未知、空闲、占用；
2. 投影 Hough（0.5° 分箱 + 环形平滑）估计主墙方向；
3. 沿主方向做匹配线滤波并剔除小连通域（clean map）；
4. 自由空间距离变换 + 分水岭种子生长，窄通道形成房间边界；
5. 按 `--merge-width-m` 合并宽开口区域，再做 Moore 轮廓跟踪与 RDP 简化；
6. 按面积排序写入 `clean_occupancy` 与 `room_id` 层。

## 边界

- 房间分割是几何方法，宽于 `--merge-width-m` 的开口会合并房间；
- 服务按请求处理单帧地图，不主动订阅话题；
- 不依赖 Python、ROS、OpenCV、SciPy，也不新增自定义消息。
