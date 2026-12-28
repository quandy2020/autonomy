# 术语

后文里的域名、通道名、坐标系名都按本页口径使用。完整清单与数字口径见[术语表](../Meta/03_glossary.md)。

## 系统与包

| 术语 | 含义 |
|---|---|
| 整机栈 | 从驱动到任务的一整套软件，不是单个算法库 |
| 域 | `autonomy/` 下按职责切分的目录，可独立编译 |
| 卫星包 | 与 `autonomy/` 平级的配套包，如 `autolink`、`automsgs` |
| 域开关 | `AUTONOMY_BUILD_<MOD>`，每个可编域一个，缺省 ON |
| 进程 | 默认可运行域对应一个进程，名字是 `autonomy.<domain>` |
| 库目标 | CMake 产物名 `autonomy_<domain>`，与进程名不是同一个字符串 |

同一个域有三种写法：`autonomy_planning` 是库目标，`autonomy::planning` 是链接名，`autonomy.planning` 是可执行文件。

## 通信

| 术语 | 含义 |
|---|---|
| 通道 | 按名字绑定的数据流；类型只是声明，身份由名字决定 |
| 写者 / 读者 | 通道两端。同进程可传对象，跨进程走共享内存 |
| 服务 | 同步一问一答 |
| 动作 | 带目标、反馈、结果的长任务 |
| launch | 按启动文件拉起并监护一组进程 |
| `/cmd_vel` | 控制输出的速度通道 |
| `/odom` | 里程计通道 |
| `/plan` | 全局路径通道 |
| `/goal_pose` | 导航目标通道 |

从 ROS 2 过来时：节点对应域进程，`topic` 对应 `channel`，`ros2 topic list` 对应 `autolink channel list`。

## 导航与定位

| 术语 | 含义 |
|---|---|
| 位姿 | 位置加朝向 |
| 变换 | 两个坐标系之间的位姿关系 |
| 坐标系链 | `map → odom → base_link → sensor` |
| 代价地图 | 分层栅格，格子里存通行成本 |
| 占据栅格 | 传感器测到的占据，取值 `-1 / 0–100` |
| 行为树 | 用顺序与条件组织任务步骤 |
| 导航器 | 组织行为树与插件，对外提供导航动作 |
| 规划器 | 根据位姿与代价地图求路径 |
| 控制器 | 跟踪路径并输出速度 |

`map` 是全局固定坐标系。`odom` 连续但会漂。`base_link` 固连车体。定位负责给出 `map → odom`。

## 构建与运行

| 术语 | 含义 |
|---|---|
| colcon 工作区 | 仓库放在 `autonomy/src/autonomy`，产物在工作区 `build/` |
| `AUTONOMY_ENV` | 宿主机工作区根，容器把它挂到 `/workspace/autonomy` |
| SpaceHero | 默认容器名，编译与运行都在里面做 |
| 启动文件 | 如 `autonomy.launch`，列出要拉起的进程 |
| 预设 | CMake 的一组配置；桌面全量以容器内 colcon 为准 |

下一步：[系统架构](02_architecture.md)。
