# 代码规范

一条命令能改掉的，不写进评审。缩进、列宽与包含排序交给 `.clang-format`；命名、边界与注释靠人。
仓库的 pre-commit 与 CI 现在只管 ansible 与文档，C++ 格式化没有网关。

![规范分三层：配置能判、人要判、网关守住，第三层对 C++ 是空的](images/fig_code_style_layers.png)

## 格式化

| 项 | 取值 | 作用 |
|---|---|---|
| 工具 | 仓库根 `.clang-format` | 编辑器与命令行读同一份配置 |
| 基风格 | Google | 缩进 4 空格，Tab 禁用 |
| 列宽 | 80 | 超过就换行，避免横向滚动 |
| 指针 | `PointerAlignment: Left` | 写成 `int* p` |
| 包含 | `IncludeBlocks: Preserve` 加 `SortIncludes: true` | 块序不动，块内排序 |
| 命名空间 | `NamespaceIndentation: None` | 不随 `namespace` 缩进 |
| 类括号 | `BraceWrapping.AfterClass: true` | 类定义的左括号换行 |

改完一个文件至少跑一次：

```bash
clang-format -i path/to/file.cpp
clang-format --dry-run -Werror path/to/file.cpp
```

第二条可以当 CI 检查用，当前没有接。

## 命名

| 对象 | 约定 | 例子 |
|---|---|---|
| 类型 | 大驼峰 | `SafetyGate` |
| 公开方法 | 大驼峰 | `ApplyVelocityCommand` |
| 模块内辅助 | 小驼峰，跟随同文件 | `resolveMapFilePath` |
| 成员 | 尾部下划线 | `options_` |
| 常量 | `k` 加大驼峰 | `kIdle`、`kStateDim` |
| 缩写常量 | 缩写全大写 | `kNCHW`、`kNHWC` |
| 命名空间 | 全小写 | `autonomy::planning` |
| 文件名 | 小写下划线 | `safety_gate.hpp` |

`autonomy/` 的头文件里按声明行统计，大驼峰方法约 6900 处，小写方法约 4000 处。后者多是构造
参数与模块内部辅助函数。新增接口跟所在模块走，同一个文件里不要两种并存。

## 文件组织

| 顺序 | 内容 | 说明 |
|---|---|---|
| 1 | 版权头 | `Copyright 2025 The Openbot Authors (duyongquan)`，Apache-2.0 |
| 2 | 头文件保护 | `#pragma once` 或 `AUTONOMY_` 前缀宏 |
| 3 | 标准库 | 块内按字母排 |
| 4 | 第三方 | 同上 |
| 5 | 本项目 | 同上 |

1578 个头文件里，847 个用 `#pragma once`，281 个用 `AUTONOMY_` 前缀宏。两种都在用，新文件跟
同目录，别在一个目录里混。

## 语言与依赖

`CMakeLists.txt` 把 `CMAKE_CXX_STANDARD` 设为 20，并打开 `CMAKE_CXX_STANDARD_REQUIRED`。
编译不过的标准特性先查编译器版本，不要先怀疑代码。

## 注释

| 类型 | 写法 |
|---|---|
| 公开接口 | 说明契约与前置条件 |
| 复杂逻辑 | 说明为什么这样做 |
| 临时方案 | 标注原因与移除条件 |

第二条最重要：注释解释「为什么」，代码本身解释「做什么」。

## 评审关注点

| 项 | 是否关注 |
|---|---|
| 格式化 | 不关注，交给工具 |
| 命名 | 关注可读性 |
| 边界条件 | 重点关注 |
| 错误处理 | 重点关注 |

把格式化排除在评审之外，评审才有精力看边界与错误处理。

## 与新文件的差异

新文件应完全符合规范；老文件保留既有风格，只在与改动相邻的代码上保持一致。全文件重排会把一次
小改动变成大 diff，评审成本随之翻倍。

## 小结

格式化由 `.clang-format` 定，命名与头文件保护跟随同目录，评审只看边界与错误处理。C++ 没有自动
网关，格式化要本地跑一次。

## 延伸阅读

- 贡献流程：[贡献流程](02_contributing.md)
- 术语：[术语表](03_glossary.md)
- 框架写法： [框架核心章节](../05_Framework/00_guide.md)
