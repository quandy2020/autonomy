# 7. 排查

```bash
autolink launch list
autolink --wait 3 channel list -v
pgrep -af autonomy.localization
autolink channel echo --once /tf
autolink channel echo --once /imu
```

| 现象 | 处理 |
|------|------|
| launch 立刻退出或找不到配置 | 当前目录必须是 `/workspace/autonomy/src/autonomy`；`AUTOLINK_LAUNCH_PATH` 指向 `autonomy/localization/launch` |
| 没有输出 | 输入话题是否在发、时间戳是否单调、图像编码、标定 YAML 是否匹配模式 |
| 双目 / RGB-D 静默 | 左右图或 RGB/深度是否同步；`--atlas-sensor` 是否与 launch 一致；是否先起 Atlas 再 publish |
| VIO 发散 | IMU 单位（rad/s、m/s²）、频率、时间戳、相机–IMU 外参 |
| 地图为空 | 跟踪是否已成功；相机是否在动、场景是否有纹理 |
| Autoviz 只有图像 | 等初始化；看 `/atlas/odometry` 是否有频率 |
| 播放过快丢帧 | `--rate 1.0`，视觉不要 `--rate 0` |
| 再次播放时间错乱 | `launch stop` 再 start；视觉和 Spires 都不要 `--loop` |
| 多个地图 / TF 打架 | `pgrep -af autonomy.localization`，只留一个后端 |
| Argus 无 `/argus/odometry` | `/imu` 与 `/points` 是否在播；单位；是否仍在 MotionInit |
| `MotionInit success` 后终端像死了 | 跟踪阶段原先没有逐帧 INFO，且 glog INFO 缓冲 30 s | 应每 ~2 s 有 `Argus tracking` / `Argus MotionInit pending`；`alsologtostderr` + `logbufsecs=0` |
| `exceeds SHM hard cap` / `acquire block failed` / `all blocks busy` | 地图 PointCloud2 超过当前 SHM 档（现为 8 MiB→64 MiB→128 MiB，硬上限 256 MiB）或 Foxglove 占住全部 reader | 重启 localization 与 Foxglove/bridge 以丢掉旧 16 MiB segment。`map_max_points` 约 80 万点。硬上限 `AUTOLINK_SHM_MAX_MSG_SIZE`。不要抢 reader 块 |
| `MotionInit success` 后立刻 `stole shm block` / `child process exit, respawn` | 初始化成功帧同步写大点云，并对 Foxglove 占用的 SHM 块抢写 | 用「成功后等第一帧 kOk 再发布、且不 steal」的二进制；`respawn_limit` 耗尽会 `All processes has died` |
| 电梯 Avia 第二次 `MotionInit success` 后 z 掉到几百米 | `eigvalue[0]<15` 被独立平面绕过，电梯窗被当成成功 | 用官方 `eig<15` 即失败的二进制；电梯内应持续 `MotionInit failed`，出梯后再成功 |
| 电梯 Avia `MotionInit failed` + `Too Less Voxel` | 室内退化，出梯后应 `MotionInit success`；失败不归档。跟踪净失败超 `degrade_bound` 才会 `system_reset (degrade)` + `Session archived` |
| 电梯后无 `/map_pmap` / 无 `Loop cross-session` | 未走官方 `reset_flag` 归档 | 心跳 `degrade=` 应上涨；日志需有 `Session archived` 后再回起点 |
| 第二次 `MotionInit success` 后无 `/map_cmap` | 重置把当前图画空后，`(0,0,30)` 被 1.5 m 门限丢掉 | 用会清 `have_last_pub_pose_` 的二进制 |
| `/map_cmap` 走着走着不涨 / 突然没点 | Autoviz Decay 队列只有 64 条；MotionInit 时空云会清 Decay | 用会发当前会话累积快照、初始化不发空 `cmap` 的二进制；Autoviz `decay_time: 0`，重启 Autoviz |
| 回环后两段图对不齐（不像视频 2:00） | 跨会话 ISAM2 后未重发 `/map_pmap` `/map_cmap` | 日志应有 `Loop cross-session` 与 `Online ISAM2 dx.p.norm`；确认 `enable_loop` / `enable_triangle` |
| Autoviz 只有原始雷达、没有绿轨迹 | Fixed Frame 用 `map`；打开 ArgusCloudMap / ArgusTrajectory |
| TUM-VI 打不开 | 目录须含完整 `mav0/`，不完整分片不能跑 |
| TUM RGB-D 找不到 `rgb.txt` | 在可写盘解压 `.tgz`，不要往只读 `/data` 里解 |
| Spires `info` 失败 | 是否有 `raw/imu.csv` 与 `raw/lidar-clouds/`（或 zip）；是否下完并解压 |
| TartanAir 没有 `--dataset` | 发布器未接入 |
| Cartographer 无 `/map` | Lua `publish_occupancy_grid`；仿真是否发 `/scan` |
| 下载脚本写失败 | 把 `AUTONOMY_DATASETS` 指到可写宿主机路径，不要写只读 `/data` |
