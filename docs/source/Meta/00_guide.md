# 参考页指南

这里放按需查阅的内容：代码规范、贡献流程、术语表、版本记录、外部资源。不构成学习路径。

## 本章解决什么

| 你要做的事 | 读哪一页 |
|---|---|
| 提交前对齐风格 | [代码规范](01_code_style.md) |
| 第一次提 PR | [贡献流程](02_contributing.md) |
| 查不熟的词 | [术语表](03_glossary.md) |
| 判断某个行为是哪一版引入的 | [版本记录](04_changelog.md) |
| 找文献、数据集、外部工具 | [外部资源](05_resources.md) |
| 找仓库与文档站 | [相关链接](06_links.md) |
| 复核正文里的规模数字 | [数字复核](validation/07_fact_audit.md) |
| 看算法页还缺什么 | [算法覆盖矩阵](validation/08_algorithm_map.md) |
| 配置写了却不生效 | [定义了却没人读的配置](validation/09_inert_settings.md) |

参考章不设阅读顺序。用法是检索。

## 写作约定

| 类型 | 要求 |
|---|---|
| 术语表 | 一行一条，附英文与缩写 |
| 版本记录 | 按版本倒序，每条一句 |
| 资源 | 给名称与用途 |

版本记录每版必更。术语表遇到新词就加。

## 更新节奏

| 页 | 频率 |
|---|---|
| 术语表 | 遇到新词就加 |
| 版本记录 | 每次发版 |
| 代码规范 | 很少变 |
| 资源与链接 | 按需 |

会被按顺序读完的页属于主干。按关键词查阅的页放在这里。

验证记录目录：[验证记录目录](validation/index.rst)。

提交文档改动前跑：

```bash
python3 docs/tools/doc_lint.py docs/source
python3 docs/tools/audit_counts.py
python3 docs/tools/gen_param_index.py --check
```

`doc_lint.py` 应打印 `failed 0`。规模数字漂移时 `audit_counts.py` 失败。参数表改过之后，`08_param_index.md` 必须重新生成。

贡献流程页写了门禁清单。术语表是固定数字的出处。版本记录只记对外行为变化。
