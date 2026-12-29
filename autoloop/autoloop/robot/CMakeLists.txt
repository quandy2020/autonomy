# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.


add_subdirectory(bringup)
add_subdirectory(drivers)
add_subdirectory(localization)
add_subdirectory(navigation)
add_subdirectory(perception)
add_subdirectory(recorder)
add_subdirectory(data_agent)
add_subdirectory(model_sync)

# Consolidated edge/robot shared library: libautoloop_robot.so
set(_autoloop_robot_stub "${CMAKE_CURRENT_BINARY_DIR}/autoloop_robot_anchor.cpp")
file(WRITE "${_autoloop_robot_stub}" "namespace autoloop { void autoloop_robot_anchor() {} }\n")

add_library(autoloop_robot SHARED "${_autoloop_robot_stub}")
set_target_properties(autoloop_robot PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR})
target_include_directories(autoloop_robot
  PUBLIC
    ${AUTOLOOP_SRC_ROOT}
    ${AUTOLOOP_GEN_DIR})
target_compile_features(autoloop_robot PUBLIC cxx_std_20)

set(_autoloop_robot_components
  autoloop_common_proto
  autoloop_common_base
  autoloop_robot_recorder_proto
  autoloop_robot_recorder
  autoloop_robot_ring_buffer
  autoloop_robot_trigger_manager
  autoloop_robot_version_stamp
  autoloop_robot_snapshot_writer
  autoloop_robot_structured_log
  autoloop_robot_telemetry
  autoloop_robot_uploader
  autoloop_robot_safety_guard
  autoloop_robot_data_agent
  autoloop_robot_model_sync
  autoloop_robot_lidar
  autoloop_robot_camera
  autoloop_robot_imu
  autoloop_robot_chassis
  autoloop_robot_localization
  autoloop_robot_planner
  autoloop_robot_controller
  autoloop_robot_costmap
  autoloop_robot_perception
)

if(APPLE)
  foreach(_comp ${_autoloop_robot_components})
    target_link_libraries(autoloop_robot PRIVATE -Wl,-force_load $<TARGET_FILE:${_comp}>)
    add_dependencies(autoloop_robot ${_comp})
  endforeach()
else()
  target_link_libraries(autoloop_robot PRIVATE
    -Wl,--whole-archive
    ${_autoloop_robot_components}
    -Wl,--no-whole-archive)
endif()

if(TARGET autoloop_autolink_headers)
  target_link_libraries(autoloop_robot PUBLIC autoloop_autolink_headers)
endif()
if(TARGET automsgs)
  target_link_libraries(autoloop_robot PUBLIC automsgs)
endif()
if(TARGET glog::glog)
  target_link_libraries(autoloop_robot PUBLIC glog::glog)
endif()
if(TARGET protobuf::libprotobuf)
  target_link_libraries(autoloop_robot PUBLIC protobuf::libprotobuf)
elseif(Protobuf_LIBRARIES)
  target_link_libraries(autoloop_robot PUBLIC ${Protobuf_LIBRARIES})
endif()
if(TARGET autoloop_json)
  target_link_libraries(autoloop_robot PUBLIC autoloop_json)
endif()
find_package(Threads REQUIRED)
target_link_libraries(autoloop_robot PUBLIC Threads::Threads)
find_package(OpenSSL QUIET)
if(OpenSSL_FOUND)
  target_link_libraries(autoloop_robot PUBLIC OpenSSL::Crypto)
  target_compile_definitions(autoloop_robot PUBLIC AUTOLOOP_WITH_OPENSSL=1)
endif()
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(ZSTD QUIET libzstd)
  if(ZSTD_FOUND)
    target_link_libraries(autoloop_robot PUBLIC ${ZSTD_LIBRARIES})
    target_compile_definitions(autoloop_robot PUBLIC AUTOLOOP_WITH_ZSTD=1)
  endif()
  pkg_check_modules(CURL QUIET libcurl)
  if(CURL_FOUND)
    target_link_libraries(autoloop_robot PUBLIC ${CURL_LIBRARIES})
    target_compile_definitions(autoloop_robot PUBLIC AUTOLOOP_WITH_CURL=1)
  endif()
endif()

option(AUTOLOOP_BUILD_RECORDER "Build autoloop.recorder binary" ON)
if(AUTOLOOP_BUILD_RECORDER)
  add_executable(autoloop.recorder recorder/recorder_main.cpp)
  target_link_libraries(autoloop.recorder PRIVATE
    autoloop_robot
    autoloop_cli11)
  target_include_directories(autoloop.recorder PRIVATE
    ${AUTOLOOP_SRC_ROOT} ${AUTOLOOP_GEN_DIR})
endif()
