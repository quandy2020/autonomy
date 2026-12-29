# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_robot_model_sync
  SOURCES
    model_sync.cpp
    model_fetcher.cpp
    local_registry.cpp
  DEPENDENCIES
    autoloop_common_base
)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(CURL QUIET libcurl)
  if(CURL_FOUND)
    target_include_directories(autoloop_robot_model_sync PRIVATE ${CURL_INCLUDE_DIRS})
    target_link_libraries(autoloop_robot_model_sync PUBLIC ${CURL_LIBRARIES})
    target_compile_definitions(autoloop_robot_model_sync PUBLIC AUTOLOOP_WITH_CURL=1)
    message(STATUS "Autoloop model_sync: libcurl HTTP/HTTPS fetch enabled")
  endif()
endif()
autoloop_test(autoloop_robot_model_sync_test
  SOURCES
    model_sync_test.cpp
  DEPENDENCIES
    autoloop_robot_model_sync
)
