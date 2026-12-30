# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License").

cmake_minimum_required(VERSION 3.20)
project(autoloop VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Internal module libraries are static archives; public deliverables are the
# two consolidated shared libraries: libautoloop_robot.so and libautoloop_cloud.so.
set(BUILD_SHARED_LIBS OFF)

# Keep public shared libs / executables in build/lib and build/bin; hide internal .a archives.
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/_internal_lib)
list(APPEND CMAKE_BUILD_RPATH
  "${CMAKE_BINARY_DIR}/lib"
  "${CMAKE_SOURCE_DIR}/../build/lib")

set(AUTOLOOP_SRC_ROOT "${CMAKE_SOURCE_DIR}/autoloop" CACHE PATH
  "Source root for common/ robot/ cloud/ includes")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")
include(AutoloopHelpers)
include(Versioning)
include(SafetyChecks)
include(Proto)
include(Glog)
include(MCAP)
include(AutoLink)
include(WorkspaceDeps)

option(BUILD_TESTING "Build Autoloop unit tests" ON)
if(BUILD_TESTING)
  enable_testing()
  find_package(GTest QUIET)
endif()

add_subdirectory(thirdparty)
add_subdirectory(autoloop/common)
add_subdirectory(autoloop/robot)
add_subdirectory(autoloop/cloud)

# Production SDK & runtime installation rules (`cmake --install build --prefix /opt/autoloop`)
include(GNUInstallDirs)
install(TARGETS autoloop_robot autoloop_cloud
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(TARGET autoloop.recorder)
  install(TARGETS autoloop.recorder RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
if(TARGET autoloop.convert)
  install(TARGETS autoloop.convert RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
install(DIRECTORY "${AUTOLOOP_SRC_ROOT}/"
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/autoloop"
  FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")
install(DIRECTORY "${AUTOLOOP_GEN_DIR}/"
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/autoloop"
  FILES_MATCHING PATTERN "*.pb.h")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/conf/"
  DESTINATION "conf"
  FILES_MATCHING PATTERN "*.pb.conf" PATTERN "*.pb.txt")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/launch/"
  DESTINATION "launch"
  FILES_MATCHING PATTERN "*.launch" PATTERN "*.md")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/autoloop/cloud/training/"
  DESTINATION "share/autoloop/training"
  FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml")
