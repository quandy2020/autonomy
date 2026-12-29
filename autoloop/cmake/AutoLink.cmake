# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.

# Prefer the workspace autolink checkout (sibling of this project).
set(_autolink_ws "${CMAKE_SOURCE_DIR}/..")
set(_autolink_ws_build "${_autolink_ws}/build")

find_path(AUTOLINK_INCLUDE_DIR
  NAMES autolink/time/time.hpp autolink/common/file.hpp
  HINTS "${_autolink_ws}/autolink"
  PATH_SUFFIXES .)

find_library(AUTOLINK_LIBRARY
  NAMES autolink
  HINTS "${_autolink_ws_build}/lib")

if(AUTOLINK_INCLUDE_DIR)
  set(AUTOLOOP_WITH_AUTOLINK ON)
  add_library(autoloop_autolink_headers INTERFACE)
  target_include_directories(autoloop_autolink_headers INTERFACE
    ${AUTOLINK_INCLUDE_DIR}
    "${_autolink_ws}/autolink/thirdparty/json/include")
  if(EXISTS "${_autolink_ws_build}/autolink")
    target_include_directories(autoloop_autolink_headers INTERFACE
      "${_autolink_ws_build}/autolink")
  endif()
  if(EXISTS "${_autolink_ws_build}/autolink/autolink")
    target_include_directories(autoloop_autolink_headers INTERFACE
      "${_autolink_ws_build}/autolink/autolink")
  endif()
  if(AUTOLINK_LIBRARY)
    target_link_libraries(autoloop_autolink_headers INTERFACE ${AUTOLINK_LIBRARY})
    message(STATUS "Autoloop: autolink library at ${AUTOLINK_LIBRARY}")
  endif()
  add_compile_definitions(AUTOLOOP_WITH_AUTOLINK=1)
  message(STATUS "Autoloop: autolink headers at ${AUTOLINK_INCLUDE_DIR}")
else()
  set(AUTOLOOP_WITH_AUTOLINK OFF)
  message(STATUS "Autoloop: autolink not found; Time/path wrap std")
endif()
