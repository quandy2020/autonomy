# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_robot_trigger_manager
  SOURCES
    trigger_manager.cpp
    trigger_rule.cpp
    trigger_campaign.cpp
  DEPENDENCIES
    autoloop_robot_ring_buffer
    autoloop_common_base
    autoloop_json
)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(CURL QUIET libcurl)
  if(CURL_FOUND)
    target_include_directories(autoloop_robot_trigger_manager PRIVATE ${CURL_INCLUDE_DIRS})
    target_link_libraries(autoloop_robot_trigger_manager PUBLIC ${CURL_LIBRARIES})
    target_compile_definitions(autoloop_robot_trigger_manager PUBLIC AUTOLOOP_WITH_CURL=1)
  endif()
endif()
autoloop_test(autoloop_robot_trigger_manager_test
  SOURCES
    trigger_manager_test.cpp
  DEPENDENCIES
    autoloop_robot_trigger_manager
)
