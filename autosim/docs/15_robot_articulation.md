# Habitat 中的机器人模型与自由度控制

机器人资源位于 `robot/<profile>/`，每个目录包含 URDF、引用的展示 mesh、来源记录 `source.json` 和上游许可证（如有）。Google 使用保留轮子连续关节的 ManiSkill URDF，因此可以控制轮子、机械臂、夹爪和头部。宇树选用 G1 人形机器人（29 自由度）和 Go2 四足机器人（12 自由度）。轮式平台选用 TurtleBot3 Burger（2 个轮子关节）和 Clearpath Husky（4 个轮子关节）。五个模型各自独立存放。

| 相关 | 链接 |
|------|------|
| 详细使用 | [16](16_usage.md) |
| 配置 | [05](05_configuration.md) |

## 查看与操作

在已有 SpaceHero 容器中运行：

```bash
docker exec -it \
  -w /workspace/autonomy/src/autonomy/autosim \
  SpaceHero scripts/run_robot_viewer.sh \
  --profile google_robot --host 0.0.0.0 --port 8765
```

浏览器访问 `http://192.168.66.124:8765`。顶部型号选择可在同一 Habitat 场景中切换机器人。查看器也订阅 `/cmd_vel`，页面上按住前进/后退/左转/右转按钮即可控制；松开停止。深灰背景便于看清黑色小腿和脚部。右侧为所有关节的滑块和数值输入，支持重置姿态、调整观察方位、仰角和距离。图像由 Habitat-Sim 渲染，浏览器只是显示画面和传送控制命令。默认监听 `127.0.0.1`；上述 LAN 示例依赖容器使用 host 网络。

使用 `--profile unitree_g1` 查看人形机器人，使用 `--profile unitree_go2` 查看四足机器人。`--scene /path/to/scene.glb` 可加载已有 Habitat 场景。

无需启动 Habitat 即可查看关节清单：

```bash
python -m autosim.robot.viewer --profile google_robot --list
```

导出一张姿态图：

```bash
python -m autosim.robot.viewer --profile google_robot \
  --joint joint_elbow=0.6 --joint joint_head_pan=0.3 \
  --output /tmp/google_robot.png
```

## 接入 autosim bridge

为每个模型提供 `config/robots/<profile>.yaml`。启动仿真和键盘控制（w/x 前后，a/d 转向，空格/s 停止）：

```bash
SCENE=empty ROBOT=unitree_go2 scripts/run.py both
```

也可以只启动仿真：`scripts/run.py sim --scene empty --robot unitree_go2
