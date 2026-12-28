# 构建、示例与排障

`automanip` 用 CMake 构建，主进程与示例是分开的目标。整仓构建会把它们一起编出来。

## 构建

```bash
cmake --preset default
cmake --build build
```

`manipulation_main.cpp` 只进主进程目标，示例各自单独链接。改 `bolza` 后建议只重建子库与示例，
主进程不用重编。

| 目标 | 产出 | 什么时候用 |
|---|---|---|
| `automanip` | 主进程可执行文件 | 接真机或上板 |
| `bolza` | 静态或动态子库 | 只调算法，被示例链接 |
| 示例 | 每例一个可执行 | 验证求解器与闭环 |

## 启动

| 目标 | 命令 | 依赖 |
|---|---|---|
| 主进程 | `automanip.launch` | 需要 URDF 与配置目录 |
| Cartpole 示例 | `cartpole_demo` | autoviz，固定坐标系 `map` |
| Ballbot 示例 | `ballbot_demo` | 同上 |
| Quadrotor 示例 | `quadrotor_demo` | 同上 |

示例通过 autolink 把 URDF、关节与轨迹发给 autoviz，在 3D 视图里闭环。启动顺序是先 autoviz、
再示例；反了会在建连阶段超时。

## 验证

1. 主进程起来后，规划请求返回的轨迹点数非零。
2. 执行后关节角误差收敛，不是单调发散。
3. 示例的代价曲线随迭代下降。
4. autoviz 里能看到模型位姿跟随轨迹。

第 3 条最容易被忽略：单纯「跑起来了」不代表求解器在工作，代价不动通常是初值或时间步长的问题。

## 排障

| 症状 | 判据 | 处置 |
|---|---|---|
| URDF 解析失败 | 启动即退，日志指向描述文件 | 检查 `$ROBOT_DESCRIPTION` 或 launch 里的路径 |
| 规划返回空轨迹 | 请求成功但点数为零 | 起终点在碰撞体内，或约束互相矛盾 |
| 示例连不上 autoviz | 建连超时 | 先起 autoviz，确认 `/robot_description` 有发布者 |
| 关节角发散 | 误差逐周期变大 | 控制增益与质量参数不匹配，先查 URDF 惯性 |
| `libbolza` 未找到 | 链接期报错 | 子库没装到前缀，重跑 `cmake --install` |
| 求解耗时超预算 | 单步超过控制周期 | 换暖启动的 `mpc`，或降迭代上限 |

排障的两条主线不同：主进程的问题多在描述文件与配置，示例的问题多在求解器与建连顺序。

下一步：[MuJoCo 抓取演示](04_mujoco_demo.md)。
