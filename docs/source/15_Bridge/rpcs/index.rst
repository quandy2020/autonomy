RPC 服务
========

对外接口按领域拆成十一个定义文件，协议总览见 :doc:`RPC 协议 <../03_rpc_protocol>`。

本目录从接入开始：先确认能连上，再看服务清单，然后按领域查字段。命令类服务（导航、跟随、
遥控、充电、地图）各占一页，页内给出字段与命令行调用示例。

阅读顺序：接入与验证 → 服务概述 → 公共类型 → 查询 / 推送 / 系统 → 命令类服务 → 集成测试。

契约校验脚本：``python3 docs/scripts/check_bridge_rpc_docs.py``

.. toctree::
   :maxdepth: 1

   RPC 协议 <../03_rpc_protocol>
   接入与验证 <01_connection_guide>
   服务概述 <02_service_overview>
   公共类型 <03_common_types>
   查询接口 <04_query_api>
   流式接口 <05_stream_api>
   系统控制 <06_system_api>
   导航命令 <07_navigation_command>
   跟随命令 <08_follow_command>
   遥控服务 <09_teleop_command>
   回充服务 <10_dock_command>
   地图命令 <11_map_command>
   平台策略与测试 <12_integration_tests>
