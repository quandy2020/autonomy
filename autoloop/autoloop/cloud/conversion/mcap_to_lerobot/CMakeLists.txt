# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_cloud_mcap_to_lerobot
  SOURCES
    converter.cpp
    field_mapping.cpp
    clock_alignment.cpp
    video_encoder.cpp
    parquet_writer.cpp
  DEPENDENCIES
    autoloop_common_base
    autoloop_cloud_record_parser
    autoloop_cloud_record_receiver
)
if(TARGET automsgs)
  target_link_libraries(autoloop_cloud_mcap_to_lerobot PUBLIC automsgs)
  target_compile_definitions(autoloop_cloud_mcap_to_lerobot PUBLIC AUTOLOOP_WITH_AUTOMSGS=1)
endif()
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(FFMPEG QUIET libavformat libavcodec libswscale libavutil)
  if(FFMPEG_FOUND)
    target_include_directories(autoloop_cloud_mcap_to_lerobot PRIVATE ${FFMPEG_INCLUDE_DIRS})
    target_link_libraries(autoloop_cloud_mcap_to_lerobot PUBLIC ${FFMPEG_LIBRARIES})
    target_compile_definitions(autoloop_cloud_mcap_to_lerobot PUBLIC AUTOLOOP_WITH_FFMPEG=1)
    message(STATUS "Autoloop video_encoder: FFmpeg MP4 encoding enabled")
  endif()
endif()
autoloop_test(autoloop_cloud_mcap_to_lerobot_test
  SOURCES
    converter_test.cpp
  DEPENDENCIES
    autoloop_cloud_mcap_to_lerobot
)
