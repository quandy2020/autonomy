gRPC 实现
=========

桥接进程内部的 gRPC 实现：异步框架、双队列、请求生命周期与处理器注册。协议层面的定义见
:doc:`RPC 协议 <../03_rpc_protocol>`。

本目录按「框架 → 队列 → 生命周期 → 处理器 → 集成」的顺序组织。子页标题不带编号，编号由
构建时的层级派生，重排页面后自动更新。

.. toctree::
   :maxdepth: 1

   gRPC 服务端 <../04_grpc>
   异步 gRPC 框架 <01_overview>
   双队列与准入 <02_dual_queue>
   请求生命周期 <03_rpc_lifecycle>
   处理器接口 <04_handler_api>
   桥接集成 <05_bridge_integration>
   上游参考 <06_upstream_reference>
   处理器注册 <07_handlers>
