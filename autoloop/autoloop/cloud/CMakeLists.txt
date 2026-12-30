# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.


add_subdirectory(ingestion)
add_subdirectory(conversion)
add_subdirectory(governance)
add_subdirectory(datasets)
add_subdirectory(simulation)
add_subdirectory(publishing)
add_subdirectory(diagnostics)
add_subdirectory(observability)

# Consolidated cloud shared library: libautoloop_cloud.so
set(_autoloop_cloud_stub "${CMAKE_CURRENT_BINARY_DIR}/autoloop_cloud_anchor.cpp")
file(WRITE "${_autoloop_cloud_stub}" "namespace autoloop { void autoloop_cloud_anchor() {} }\n")

add_library(autoloop_cloud SHARED
  "${_autoloop_cloud_stub}"
  pipeline_service.cpp)
set_target_properties(autoloop_cloud PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR})
target_include_directories(autoloop_cloud
  PUBLIC
    ${AUTOLOOP_SRC_ROOT}
    ${AUTOLOOP_GEN_DIR})
target_compile_features(autoloop_cloud PUBLIC cxx_std_20)

set(_autoloop_cloud_components
  autoloop_cloud_record_receiver
  autoloop_cloud_record_parser
  autoloop_cloud_dedup
  autoloop_cloud_mcap_to_lerobot
  autoloop_cloud_auto_label
  autoloop_cloud_human_review
  autoloop_cloud_failure_pool
  autoloop_cloud_success_pool
  autoloop_cloud_metadata_store
  autoloop_cloud_lerobot_builder
  autoloop_cloud_regression_set
  autoloop_cloud_scenarios
  autoloop_cloud_replay
  autoloop_cloud_model_registry
  autoloop_cloud_model_publisher
  autoloop_cloud_monitor_bridge
  autoloop_cloud_trace_index
  autoloop_cloud_replay_tools
  autoloop_cloud_regression_runner
  autoloop_cloud_log_ingestion
  autoloop_cloud_telemetry_gate
)

if(APPLE)
  foreach(_comp ${_autoloop_cloud_components})
    target_link_libraries(autoloop_cloud PRIVATE -Wl,-force_load $<TARGET_FILE:${_comp}>)
    add_dependencies(autoloop_cloud ${_comp})
  endforeach()
else()
  target_link_libraries(autoloop_cloud PRIVATE
    -Wl,--whole-archive
    ${_autoloop_cloud_components}
    -Wl,--no-whole-archive)
endif()

find_package(Threads REQUIRED)
target_link_libraries(autoloop_cloud PUBLIC autoloop_robot autoloop_json Threads::Threads)
find_package(OpenSSL QUIET)
if(OpenSSL_FOUND)
  target_link_libraries(autoloop_cloud PUBLIC OpenSSL::SSL OpenSSL::Crypto)
endif()
find_package(CURL QUIET)
if(CURL_FOUND)
  target_link_libraries(autoloop_cloud PUBLIC CURL::libcurl)
  target_compile_definitions(autoloop_cloud PUBLIC AUTOLOOP_WITH_CURL=1)
endif()
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(SQLITE3 QUIET sqlite3)
  if(SQLITE3_FOUND)
    target_link_libraries(autoloop_cloud PUBLIC ${SQLITE3_LIBRARIES})
    target_compile_definitions(autoloop_cloud PUBLIC AUTOLOOP_WITH_SQLITE3=1)
  endif()
  pkg_check_modules(LIBPQ QUIET libpq)
  if(LIBPQ_FOUND)
    target_link_libraries(autoloop_cloud PUBLIC ${LIBPQ_LIBRARIES})
    target_compile_definitions(autoloop_cloud PUBLIC AUTOLOOP_WITH_LIBPQ=1)
  endif()
  pkg_check_modules(FFMPEG QUIET libavformat libavcodec libswscale libavutil)
  if(FFMPEG_FOUND)
    target_link_libraries(autoloop_cloud PUBLIC ${FFMPEG_LIBRARIES})
    target_compile_definitions(autoloop_cloud PUBLIC AUTOLOOP_WITH_FFMPEG=1)
  endif()
endif()

add_executable(autoloop.convert
  conversion/cli/main.cpp
  conversion/cli/convert_command.cpp
  conversion/cli/check_command.cpp)
target_link_libraries(autoloop.convert PRIVATE autoloop_cloud)
target_include_directories(autoloop.convert PRIVATE
  ${AUTOLOOP_SRC_ROOT} ${AUTOLOOP_GEN_DIR})

autoloop_test(autoloop_closed_loop_e2e_test
  SOURCES
    closed_loop_e2e_test.cpp
  DEPENDENCIES
    autoloop_cloud
)
