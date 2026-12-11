# 安装问题

安装阶段的失败集中在三处：前缀、版本、网络。本页按症状给出判断与处理。

![三条分诊：前缀、版本、网络；底部是五条最常见报错](images/fig_install_triage.png)

## 找不到依赖

| 现象 | 原因 | 处理 |
|---|---|---|
| 提示找不到某包 | 前缀里没有 | 重跑依赖脚本 |
| 提示版本不符 | 版本过旧或过新 | 按脚本指定的版本 |
| 两处都能找到 | 前缀混用 | 统一前缀 |

第三条最隐蔽：能找到但版本不同，链接时选哪个取决于查找顺序。

## 系统包与源码包

| 类型 | 建议 |
|---|---|
| 编译器与工具 | 系统包 |
| 消息与优化库 | 源码前缀 |

第二行不是偏好：系统版本常常不满足 ABI 要求，混用会在运行期崩溃而不是编译期报错。

## 网络问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 下载超时 | 网络受限 | 配置镜像或代理 |
| 中途失败 | 传输中断 | 续装 |
| 校验失败 | 文件损坏 | 清理后重下 |

第二条依赖脚本支持从中断处继续，不必从头。

## 常见报错原文

下面五条是配置阶段最常撞见的原文，可以直接按字符串搜代码定位。

| 报错原文 | 触发条件 | 处理 |
|---|---|---|
| `automsgs missing at <src>/automsgs` | clone 时没带子模块 | `git submodule update --init --recursive` |
| `autolink missing at <src>/autolink` | 同上 | 同上 |
| `grpc_cpp_plugin not found` | 有 gRPC 运行时，缺代码生成插件 | 装 `protobuf-compiler-grpc`，或关 `BUILD_GRPC` |
| `autonomy/bridge requires BUILD_GRPC=ON` | 关了 gRPC 却仍要编 bridge | 打开 `BUILD_GRPC`，或把 bridge 移出清单 |
| `Unknown build module '<名字>'. Supported modules: ...` | `AUTONOMY_BUILD_MODULES` 写了不存在的域 | 照提示里的 supported 列表改 |

前两条来自 `cmake/Functions.cmake`，第三条来自 `cmake/ProtoHelper.cmake`，后两条来自
`cmake/SelectModules.cmake`。定位方式就是在这三个文件里搜原文，比按症状猜快。

## 验证

三条命令确认安装结果：

```bash
ls /usr/local/lib/cmake | head
protoc --version
ldd /usr/local/lib/libprotobuf.so | head -3
```

第二条的版本应与前缀中一致；第三条不应出现找不到。

## 常见误判

| 误判 | 事实 |
|---|---|
| 装了就等于能用 | 还要能被找到 |
| 编译过了就没问题 | 运行期还缺库 |
| 报错一定是缺包 | 也可能是版本冲突 |

## 重装前先确认

多数「装坏了」的情况重跑依赖脚本即可恢复：脚本按固定顺序执行，已完成的步骤会被跳过。
整体重装系统的必要性远低于直觉。

## 前缀混用的判断

前缀混用的症状是「能找到但版本不对」。判断方法只有一条：比较实际加载的路径与预期前缀。
两者不同，就说明有另一份安装在先。

## 小结

安装问题看三点：前缀是否统一、版本是否同源、网络是否稳定。验证以「能找到、能加载」为准。

## 延伸阅读

- 依赖细节： [安装章节的依赖安装](../02_Installation/04_dependencies.md)
- 构建：[构建问题](03_build.md)
- 环境： [安装章节的环境配置](../02_Installation/07_environment.md)
