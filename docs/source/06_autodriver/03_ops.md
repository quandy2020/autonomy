# 构建、启动与排障

`autodriver` 有自己的构建脚本，也能被仓库根的 CMake 一起构建。两条路径产物一致，区别只在要不要单独迭代驱动层。

## 构建

单独构建走脚本，先准备 CMake 前缀：

```bash
export AUTONOMY_PREFIX=$PWD/install/autonomy
./autodriver.sh build
./autodriver.sh test
./autodriver.sh install --prefix ./install
```

脚本依赖前缀里已有 `libautolink.so` 与 `libautomsgs.so`，缺了就停在链接阶段。整仓构建不需要脚本，
根 `CMakeLists.txt` 会把 autodriver 一起编进来。

| 场景 | 用哪条路 | 代价 |
|---|---|---|
| 只改驱动层 | `autodriver.sh build` | 需要已有前缀，循环最快 |
| 改了消息或通道 | 根 CMake 全量构建 | 慢，但依赖顺序自动正确 |
| 只跑单元测试 | `autodriver.sh test` | 不产出可部署产物 |

改了 `automsgs` 里的消息定义后必须回到全量构建：脚本不会替你重编上游库，容易出现头文件与库版本错配。

## 启动

| 场景 | 命令 | 说明 |
|---|---|---|
| 默认配置 | `autodriver.launch` | 读 `$AUTODRIVER_PATH/config/autodriver_hardware.yaml` |
| JetAuto 底盘 | `jetauto.launch` | 覆盖 `chassis.backend` 与运动学 |
| L1W 底盘 | `l1w.launch` | 同上，厂商不同 |

启动前必须导出的环境变量只有一个：`AUTODRIVER_PATH`，指向**含** `config/` 的包根。回退路径是
`$AUTODRIVER_DISTRIBUTION_HOME/share/autodriver/config/`，两者都没有时进程直接退出。

## 验证

1. 通道上有传感器数据，且频率与配置里的标称值相差不超过一成。
2. 时间戳单调递增，跨设备差值稳定在毫秒级。
3. 发零速指令，底盘回执正常，没有门控拒绝日志。
4. 拔掉一个传感器，进程不崩，只缺对应通道。

四条都过，才说明这一层是通的。只做第一条，容易把「有数据但时基错」当成通过。

## 排障

| 症状 | 判据 | 处置 |
|---|---|---|
| `failed to load autodriver config` | 启动即退，日志只一行 | 检查 `AUTODRIVER_PATH` 是否指到包根而非 `config` |
| `undefined symbol: ...ChassisManager::Start` | 链接期或运行期缺符号 | `LD_LIBRARY_PATH` 里旧 `libautodriver.so` 盖住了新库，按 `nm -D` 确认后改路径 |
| launch 找不到 `autodriver.launch` 或 DAG | 启动报文件缺失 | 安装前缀里缺 launch 目录，重跑 `install --prefix` |
| 有数据但算法层收不到 | 通道名不匹配 | 对照 `autonomy` 侧订阅名，改配置而非改代码 |
| 底盘不动但无报错 | 门控拒绝或 `enable: false` | 先看 `chassis.enable`，再看门控日志 |
| 频率忽高忽低 | 采集线程与主循环抢 CPU | 调线程优先级，不要靠在回调里 sleep |

排障顺序固定：先确认配置加载成功，再确认通道建立，最后才看执行链。

下一步：[传感器接入手册](04_sensors.md)。
