# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.

add_subdirectory(proto)

autoloop_library(autoloop_robot_recorder
  SOURCES
    bt_attribution.cpp
    clock.cpp
    convert.cpp
    disk_guard.cpp
    episode.cpp
    event_graph.cpp
    hash_chain.cpp
    mcap_writer.cpp
    metrics.cpp
    observation.cpp
    pipeline.cpp
    player.cpp
    recorder.cpp
    replay.cpp
    rolling_buffer.cpp
    root_cause.cpp
    safety_latch.cpp
    safety_monitor.cpp
    sidecar.cpp
    signals.cpp
    subscriber.cpp
    trigger.cpp
    upload.cpp
    value_tier.cpp
    version_tuple.cpp
  DEPENDENCIES
    autoloop_common_base
    autoloop_robot_recorder_proto
    autoloop_json)
if(TARGET autoloop_autolink_headers)
  target_link_libraries(autoloop_robot_recorder PUBLIC autoloop_autolink_headers)
endif()
if(TARGET automsgs)
  target_link_libraries(autoloop_robot_recorder PUBLIC automsgs)
endif()
if(TARGET glog::glog)
  target_link_libraries(autoloop_robot_recorder PUBLIC glog::glog)
endif()
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(ZSTD QUIET libzstd)
  if(ZSTD_FOUND)
    target_include_directories(autoloop_robot_recorder PRIVATE ${ZSTD_INCLUDE_DIRS})
    target_link_libraries(autoloop_robot_recorder PUBLIC ${ZSTD_LIBRARIES})
    target_compile_definitions(autoloop_robot_recorder PUBLIC AUTOLOOP_WITH_ZSTD=1)
    message(STATUS "Autoloop recorder: zstd chunk compression enabled")
  endif()
  pkg_check_modules(CURL QUIET libcurl)
  if(CURL_FOUND)
    target_include_directories(autoloop_robot_recorder PRIVATE ${CURL_INCLUDE_DIRS})
    target_link_libraries(autoloop_robot_recorder PUBLIC ${CURL_LIBRARIES})
    target_compile_definitions(autoloop_robot_recorder PUBLIC AUTOLOOP_WITH_CURL=1)
  endif()
endif()

autoloop_test(autoloop_robot_recorder_test
  SOURCES recorder_test.cpp
  DEPENDENCIES autoloop_robot_recorder)
