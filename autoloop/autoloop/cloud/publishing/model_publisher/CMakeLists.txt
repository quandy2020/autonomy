# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_cloud_model_publisher
  SOURCES
    model_publisher.cpp
    canary_rollout.cpp
    http_model_server.cpp
  DEPENDENCIES
    autoloop_common_base
)
find_package(OpenSSL QUIET)
if(OpenSSL_FOUND)
  target_link_libraries(autoloop_cloud_model_publisher PUBLIC OpenSSL::SSL OpenSSL::Crypto)
  target_compile_definitions(autoloop_cloud_model_publisher PUBLIC AUTOLOOP_WITH_OPENSSL=1)
  message(STATUS "Autoloop http_model_server: OpenSSL TLS/HTTPS enabled")
endif()
autoloop_test(autoloop_cloud_model_publisher_test
  SOURCES
    model_publisher_test.cpp
  DEPENDENCIES
    autoloop_cloud_model_publisher
    autoloop_robot_model_sync
)
