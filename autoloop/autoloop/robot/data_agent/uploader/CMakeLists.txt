# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_robot_uploader
  SOURCES
    uploader.cpp
    upload_queue.cpp
    resumable_upload.cpp
  DEPENDENCIES
    autoloop_robot_trigger_manager
    autoloop_common_base
)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(CURL QUIET libcurl)
  if(CURL_FOUND)
    target_include_directories(autoloop_robot_uploader PRIVATE ${CURL_INCLUDE_DIRS})
    target_link_libraries(autoloop_robot_uploader PUBLIC ${CURL_LIBRARIES})
    target_compile_definitions(autoloop_robot_uploader PUBLIC AUTOLOOP_WITH_CURL=1)
  endif()
endif()
autoloop_test(autoloop_robot_uploader_test
  SOURCES
    uploader_test.cpp
  DEPENDENCIES
    autoloop_robot_uploader
)
