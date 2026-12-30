# localization

`autonomy.localization` 提供三种后端：

- **Atlas**（可选 GPLv3）：单目、双目、RGB-D 视觉 SLAM，以及对应的视觉惯性模式。默认构建关闭，需 `-DAUTONOMY_ENABLE_GPL_SLAM=ON` 开启（见根目录 [THIRD_PARTY.md](../../THIRD_PARTY.md)）。
- **Argus**：激光–惯性 Voxel-SLAM（Apache-2.0，默认启用；可选 ORB 视觉前端同样由 `-DAUTONOMY_ENABLE_GPL_SLAM=ON` 控制）。
- **Cartographer**：AutoSim 2D 激光定位与建图（Apache-2.0，默认启用）。

## 使用

操作步骤（编译、下载数据、Atlas / Argus / Cartographer、Autoviz、排查）写在：

**[定位指南](../../docs/source/03_autonomy/localization/00_guide.md)**

同一时刻只起一个定位后端。launch 必须在 `/workspace/autonomy/src/autonomy` 启动，否则相对配置路径无法解析。

```bash
docker exec -it SpaceHero /bin/bash
cd /workspace/autonomy
colcon build --packages-up-to autonomy
```

数据集一键下载：`scripts/download_datasets.sh`（参数见 [数据集](../../docs/source/07_autosim/10_dataset.md)）。

## 实现与仓库文档

- [Atlas](atlas/README.md)
- [Argus](argus/README.md)
- [Argus Voxel-SLAM](argus/docs/13_voxel_slam.md)
- [定位指南](../../docs/source/03_autonomy/localization/00_guide.md)
- [数据集](../../docs/source/07_autosim/10_dataset.md)
- [AutoSim Atlas 验证](../../docs/source/07_autosim/00_guide.md)
