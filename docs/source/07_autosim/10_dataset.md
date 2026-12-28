# 数据采集与 LeRobot

仿真可以把遥操或策略闭环的轨迹写成 LeRobot v2.1 目录，直接给模仿学习用。采集挂在运行循环上，
按帧率门控，不动控制路径。

## 数据通路

```mermaid
%%{init: {'flowchart': {'rankSpacing': 24, 'nodeSpacing': 16, 'padding': 6, 'wrappingWidth': 280}}}%%
flowchart LR
  A["cmd_vel / 策略输出"] --> B["Runner.cycle"]
  B --> C["DatasetCollector.tick"]
  C --> D["Episode 帧缓存"]
  D -->|flush| E["LeRobotWriter"]
  E --> F["parquet + mp4 + meta"]

  classDef entry fill:#eff6ff,stroke:#2563eb,stroke-width:1.5px,color:#1e293b
  classDef process fill:#f8fafc,stroke:#94a3b8,stroke-width:1.5px,color:#1e293b
  classDef data fill:#ecfdf5,stroke:#059669,stroke-width:1.5px,color:#1e293b
  class A entry
  class B,C,D process
  class E,F data
  linkStyle default stroke:#64748b,stroke-width:1.4px
```

## 差速底盘的特征

| 键 | 形状 | 含义 |
|---|---|---|
| `observation.state` | `[5]` | `x, y, yaw, vx, wz` |
| `action` | `[2]` | 指令 `vx, wz` |
| `observation.images.rgb` | `H×W×3` | 主相机，可选 |
| `observation.laser` | `[N]` | 2D 激光，可选 |
| 索引列 | 标量 | `timestamp`、`frame_index`、`episode_index` 等 |

索引列由 LeRobot 规范固定，不要改名；改了就加载不回来。图像与激光按需开启，开得越多，写盘越慢。

## 配置

```yaml
habitat:
  dataset:
    enabled: true
    root: datasets/fake_demo
    repo_id: autosim/fake_demo
    task: navigate
    fps: 10.0
    episode_frames: 200
    max_episodes: 0
    include_image: true
    include_laser: true
```

`habitat.record` 与 `habitat.dataset` 等价。`episode_frames` 为 0 表示进程退出时整段 flush；
`max_episodes` 为 0 表示不限集数。`include_people` 打开后会多写一份行人 JSONL。

| 依赖 | 缺失时的行为 |
|---|---|
| `pyarrow` | 写不出 parquet，采集报错 |
| `opencv-python` | 视频回退成 PNG/PPM，体积变大 |

## 使用要点

1. 先用 `fake` 后端跑通采集，再换到 `habitat` 或 `isaac`，避免把渲染问题当成采集问题。
2. `fps` 要小于等于控制频率，否则同一步会被记两次。
3. 采集目录与回放目录分开，混在一起会让 episode 编号错乱。
4. 训练前检查 LeRobot 的 `info.json` 里的特征名与训练脚本一致。

下一章：[可视化指南](../08_autoviz/00_guide.md)。
