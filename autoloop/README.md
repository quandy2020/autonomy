# Autoloop

机器人端云数据闭环：机上 `data_agent` 旁路采集与上传，云端入库、转换、治理、训练、发布，再经 `model_sync` 回灌机上。

不替代 `autonomy` 的 planning / control / perception。机上证据进程为 `autoloop.recorder`。

## 布局

- `cmake/` CMake 模块
- `autoloop/common` 协议与薄封装（path/time 转发 autolink）
- `autoloop/robot` 机上代理、同步、bringup
- `autoloop/cloud` 入库 → 转换 → 治理 → 训练 → 发布
- 文档：[Autoloop 文档](../docs/source/10_autoloop/00_guide.md)（闭环分层与运行）

包含根：`AUTOLOOP_SRC_ROOT` → `autoloop/`。头文件写成 `#include "common/..."`、`"robot/..."`、`"cloud/..."`。

## 构建

```bash
cmake --preset default
cmake --build build
```
