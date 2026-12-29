# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.

autoloop_library(autoloop_common_base
  SOURCES
    ed25519_util.cpp
    hash_util.cpp
    json_util.cpp
    path_util.cpp
    rt_thread.cpp
    time_util.cpp
  DEPENDENCIES
    autoloop_common_proto)
if(TARGET autoloop_autolink_headers)
  target_link_libraries(autoloop_common_base PUBLIC autoloop_autolink_headers)
endif()
target_compile_definitions(autoloop_common_base PUBLIC
  AUTOLOOP_DEFAULT_CONF_DIR="${CMAKE_SOURCE_DIR}/conf")
find_package(Threads REQUIRED)
target_link_libraries(autoloop_common_base PUBLIC Threads::Threads)
find_package(OpenSSL QUIET)
if(OpenSSL_FOUND)
  target_link_libraries(autoloop_common_base PUBLIC OpenSSL::Crypto)
  target_compile_definitions(autoloop_common_base PUBLIC AUTOLOOP_WITH_OPENSSL=1)
  message(STATUS "Autoloop crypto: OpenSSL Ed25519 PKI enabled")
endif()

autoloop_test(autoloop_common_base_test
  SOURCES
    hash_util_test.cpp
    json_util_test.cpp
    time_util_test.cpp
    path_util_test.cpp
    status_test.cpp
  DEPENDENCIES
    autoloop_common_base
    Threads::Threads)
