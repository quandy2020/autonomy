# gzsim

Gazebo Sim（Fortress / `ign gazebo`）WorldBackend。

- 默认把 `habitat.scenario` 占据栅格编成 SDF 墙盒。
- `habitat.path` 指向 `.sdf` / `.world` 时加载该世界。
- 启动：`python3 src/autonomy/autosim/scripts/run.py -b gzsim -m nav`
