# 相关链接

仓库、文档站与关键目录的入口集中在这一页；改地址只改这里。

## 入口

| 对象 | 地址 | 说明 |
|---|---|---|
| 主仓库 | <https://github.com/quandy2020/autonomy> | 源码、Issue、PR |
| 克隆 | `git clone --recurse-submodules https://github.com/quandy2020/autonomy.git` | 必须带 `--recurse-submodules` |
| 文档源 | `docs/source` | 本页所在的目录 |
| 本地预览 | 见[首页](../index.rst)的构建命令 | `sphinx -b html source build` |

文档站域名随部署环境而变，本文不固化在线地址；要看最新版就用仓库里的 `docs/source` 自行构建，
或看仓库 README 里给出的站点入口。

## 目录速查

| 想看 | 目录 |
|---|---|
| 业务域 | `autonomy/`（14 个可编域） |
| 消息定义 | `automsgs/proto/`（`msgs/` 24 组 + `rpcs/` + `actions/`） |
| 通信实现 | `autolink/autolink/` |
| 可视化 | `autoviz/autoviz/` |
| 仿真 | `autosim/autosim/` |
| 数据闭环 | `autoloop/autoloop/` |
| 基准数据 | `autolink/docs/autolink_vs_ros/data/`（原始 JSON） |
| 写作规范 | `docs/source/STYLE.md` |

## 文档内导航

| 想找 | 去哪 |
|---|---|
| 上手 | [入门指南](../00_Start/00_guide.md)、[快速安装](../01_Build/01_quickstart.md) |
| 架构 | [框架核心](../03_autonomy/common/00_guide.md)、[通信层](../04_autolink/00_guide.md) |
| 调定位与地图 | [定位](../03_autonomy/localization/00_guide.md)、[地图](../03_autonomy/map/00_guide.md) |
| 调规划与控制 | [规划](../03_autonomy/planning/00_guide.md)、[控制](../03_autonomy/control/00_guide.md) |
| 调感知与预测 | [感知](../03_autonomy/perception/00_guide.md)、[预测](../03_autonomy/prediction/00_guide.md) |
| 交付 | [安装构建](../01_Build/00_guide.md)、[运行部署](../02_Run/00_guide.md)、[通信桥接](../03_autonomy/bridge/00_guide.md) |
| 术语与数字口径 | [术语表](03_glossary.md) |

## 维护约定

| 约定 | 说明 |
|---|---|
| 链接集中 | 正文少嵌外链，统一指向本页 |
| 地址变化 | 只改本页 |
| 失效检查 | 构建时校验相对链接（`tools/doc_lint.py` 的 L6） |

第二条是集中放置的理由：仓库地址或文档站域名变化时，只需改一处。

## 失效处理

链接失效时优先修本页，而不是在正文里补新地址。正文里已经出现的外链，应尽量改成本页引用，
减少未来需要同步的位置。

## 找不到东西时

| 找什么 | 先看 |
|---|---|
| 某个命令 | [开发工具](../04_autolink/08_tools.md) |
| 某个参数 | 对应域的配置页（如[任务配置](../03_autonomy/task/04_configuration.md)） |
| 某个错误 | [常见问题](../12_FAQ/00_guide.md) |
| 某个版本变化 | [版本记录](04_changelog.md) |

第二条尤其常用：参数改动后行为不符预期时，先查该域配置页的默认值，再看自己覆盖了哪一层。
