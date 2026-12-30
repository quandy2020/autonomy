# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.

function(autoloop_library name)
  cmake_parse_arguments(ARG "" "" "SOURCES;DEPENDENCIES;INCLUDES" ${ARGN})
  add_library(${name} STATIC ${ARG_SOURCES})
  target_include_directories(${name}
    PUBLIC
      ${AUTOLOOP_SRC_ROOT}
      ${AUTOLOOP_GEN_DIR}
      ${ARG_INCLUDES})
  target_compile_features(${name} PUBLIC cxx_std_20)
  if(TARGET automsgs)
    target_link_libraries(${name} PUBLIC automsgs)
    target_compile_definitions(${name} PUBLIC AUTOLOOP_WITH_AUTOMSGS=1)
  endif()
  if(ARG_DEPENDENCIES)
    target_link_libraries(${name} PUBLIC ${ARG_DEPENDENCIES})
  endif()
endfunction()

function(autoloop_test name)
  cmake_parse_arguments(ARG "" "" "SOURCES;DEPENDENCIES" ${ARGN})
  if(NOT BUILD_TESTING)
    return()
  endif()
  if(NOT TARGET GTest::gtest_main)
    return()
  endif()
  add_executable(${name} ${ARG_SOURCES})
  set_target_properties(${name} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests")
  target_link_libraries(${name} PRIVATE ${ARG_DEPENDENCIES} GTest::gtest_main)
  target_include_directories(${name} PRIVATE ${AUTOLOOP_SRC_ROOT} ${AUTOLOOP_GEN_DIR})
  add_test(NAME ${name} COMMAND ${name})
endfunction()
