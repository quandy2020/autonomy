# Copyright 2025 The Openbot Authors (duyongquan)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# -----------------------------------------------------------------------------
# autonomy/localization — SLAM / pose estimation (atlas, Argus, Cartographer, …)
#
# Builds
#   autonomy_localization / autonomy::localization
#   autonomy.localization
#   argus/   → Argus::argus (add_subdirectory)
#   atlas/   subdirectory (offline runners)
#
# Toggle
#   AUTONOMY_BUILD_LOCALIZATION
# -----------------------------------------------------------------------------

# --- license / optional visual SLAM toggles ----------------------------------
# Atlas and Argus's ORB-SLAM3 visual frontend retain upstream GPLv3 licenses.
# Keep them opt-in (OFF by default) so default builds stay Apache-2.0 clean.
option(AUTONOMY_BUILD_ATLAS
  "Build Atlas visual SLAM backend (GPLv3, derived from ORB-SLAM3)"
  ${AUTONOMY_ENABLE_GPL_SLAM})
if(NOT DEFINED CACHE{ARGUS_BUILD_VISUAL_SLAM})
  set(ARGUS_BUILD_VISUAL_SLAM ${AUTONOMY_ENABLE_GPL_SLAM} CACHE BOOL
    "Build Argus ORB visual/visual-inertial SLAM pipeline (GPLv3)")
endif()
set(_autonomy_need_fbow OFF)
if(AUTONOMY_BUILD_ATLAS OR ARGUS_BUILD_VISUAL_SLAM)
  set(_autonomy_need_fbow ON)
  message(WARNING
    "autonomy/localization: GPLv3 visual SLAM enabled "
    "(AUTONOMY_BUILD_ATLAS=${AUTONOMY_BUILD_ATLAS}, "
    "ARGUS_BUILD_VISUAL_SLAM=${ARGUS_BUILD_VISUAL_SLAM}). "
    "See THIRD_PARTY.md for license obligations.")
endif()

# --- dependencies ------------------------------------------------------------
# OpenCV is resolved in autonomy/common (prefer OpenCV 5 when co-installed with
# FBow). Re-find only if common has not run yet.
if(NOT OpenCV_FOUND)
  autocmake_find(OpenCV REQUIRED PRIVATE)
endif()
autocmake_find(PCL REQUIRED PRIVATE
  COMPONENTS common features filters io kdtree segmentation surface)
autocmake_find(TBB REQUIRED PRIVATE)
autocmake_find(OpenMP PRIVATE QUIET)
autocmake_find(LuaGoogle REQUIRED PRIVATE)
if(_autonomy_need_fbow)
  autocmake_find(FBow REQUIRED PRIVATE)
else()
  autocmake_find(FBow PRIVATE QUIET)
endif()
autocmake_find(ZLIB REQUIRED PRIVATE)
autocmake_find(PkgConfig REQUIRED PRIVATE)
pkg_check_modules(CAIRO REQUIRED IMPORTED_TARGET cairo)
autocmake_find(opentelemetry-cpp PRIVATE QUIET CONFIG)

set(_localization_required_pkgs OpenCV PCL TBB LuaGoogle ZLIB PkgConfig)
if(_autonomy_need_fbow)
  list(APPEND _localization_required_pkgs FBow)
endif()
foreach(_pkg IN ITEMS ${_localization_required_pkgs})
  if(NOT ${_pkg}_FOUND)
    message(FATAL_ERROR "localization: ${_pkg} is required")
  endif()
endforeach()

# FBow's exported INTERFACE_LINK_LIBRARIES dumps every OpenCV module name from
# its build tree. Keep the .so, drop the transitive OpenCV list so we use the
# single OpenCV selected above (avoids OpenCV4+OpenCV5 dual-ABI / protobuf abort).
if(TARGET fbow::fbow)
  set_property(TARGET fbow::fbow PROPERTY INTERFACE_LINK_LIBRARIES "")
endif()

if(NOT TARGET autonomy_opencv)
  add_library(autonomy_opencv INTERFACE)
  target_include_directories(autonomy_opencv SYSTEM INTERFACE
    $<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>)
  target_link_libraries(autonomy_opencv INTERFACE ${OpenCV_LIBS})
endif()

# --- Argus (optional external checkout) --------------------------------------
# Argus may be removed independently. Atlas must remain buildable without
# restoring or changing that external component.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/argus/CMakeLists.txt")
  # Autolink ArgusNode feeds AutoMsgs IMU/clouds into Voxel-SLAM.
  set(ARGUS_BUILD_MESSAGE_ADAPTERS ON CACHE BOOL
    "Build Argus AutoMsgs conversions" FORCE)
  if(NOT DEFINED CACHE{ARGUS_BUILD_INSTALL})
    set(ARGUS_BUILD_INSTALL OFF CACHE BOOL
      "Install/export Argus as a standalone CMake package")
  endif()
  if(NOT DEFINED CACHE{ARGUS_BUILD_APPS})
    set(ARGUS_BUILD_APPS ${BUILD_TOOLS} CACHE BOOL
      "Build Argus offline apps (offline_livo, …)")
  endif()
  if(NOT DEFINED CACHE{ARGUS_BUILD_TESTS})
    set(ARGUS_BUILD_TESTS OFF CACHE BOOL "Build Argus unit tests")
  endif()
  add_subdirectory(argus)
endif()

# Atlas owns its ORB-SLAM3 (GPLv3), AutoMsgs adapter, and Autolink node targets.
# Keep the entire subdirectory out of the parent source glob below, and build it
# only when explicitly opted in via AUTONOMY_ENABLE_GPL_SLAM / AUTONOMY_BUILD_ATLAS.
if(AUTONOMY_BUILD_ATLAS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/atlas/CMakeLists.txt")
  add_subdirectory(atlas)
endif()

# --- sources (atlas / cartographer / localization_server; not argus/) --------
file(GLOB_RECURSE AUTONOMY_LOCALIZATION_SRCS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "main\\.cpp$")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "_test\\.cpp$")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "/test_[^/]+\\.cpp$")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "/(fake_|mock_)")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "test_helpers")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "/atlas/")
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "/ORB_SLAM3/")
# Argus is built by add_subdirectory(argus) → Argus::argus.
list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "/argus/")
if(NOT TARGET Argus::argus)
  list(FILTER AUTONOMY_LOCALIZATION_SRCS EXCLUDE REGEX "/argus_node\\.cpp$")
endif()

# --- library -----------------------------------------------------------------
autocmake_library(autonomy_localization
  SHARED
  NO_EXPORT
  SOURCES ${AUTONOMY_LOCALIZATION_SRCS}
  INCLUDES
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_BINARY_DIR}
  DEPENDENCIES
    autonomy_common
    autonomy_proto
    autonomy_transform
    autonomy_opencv
    $<TARGET_NAME_IF_EXISTS:Ipopt::Ipopt>
    $<TARGET_NAME_IF_EXISTS:OpenMP::OpenMP_CXX>
    $<TARGET_NAME_IF_EXISTS:FBow::fbow>
    $<TARGET_NAME_IF_EXISTS:PkgConfig::CAIRO>
    ZLIB::ZLIB
    $<TARGET_NAME_IF_EXISTS:BT::behaviortree_cpp>
    $<TARGET_NAME_IF_EXISTS:behaviortree_cpp::behaviortree_cpp>
    $<TARGET_NAME_IF_EXISTS:opentelemetry-cpp::opentelemetry_trace>
    $<TARGET_NAME_IF_EXISTS:CUDA::cudart>
    $<$<BOOL:${BUILD_GRPC}>:grpc++>
    $<$<BOOL:${BUILD_GRPC}>:grpc>
    $<TARGET_NAME_IF_EXISTS:gRPC::grpc++_reflection>)
add_library(autonomy::localization ALIAS autonomy_localization)

if(TARGET autonomy::localization_atlas)
  target_compile_definitions(autonomy_localization PUBLIC AUTONOMY_HAS_ATLAS=1)
  target_link_libraries(autonomy_localization PRIVATE autonomy::localization_atlas)
else()
  target_compile_definitions(autonomy_localization PUBLIC AUTONOMY_HAS_ATLAS=0)
endif()

# Link Argus only when its separately managed checkout is available.
if(TARGET Argus::argus)
  target_compile_definitions(autonomy_localization PRIVATE AUTONOMY_HAS_ARGUS=1)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_link_libraries(autonomy_localization PUBLIC
      "-Wl,--no-as-needed" Argus::argus "-Wl,--as-needed")
  else()
    target_link_libraries(autonomy_localization PUBLIC Argus::argus)
  endif()
else()
  target_compile_definitions(autonomy_localization PRIVATE AUTONOMY_HAS_ARGUS=0)
endif()

target_include_directories(autonomy_localization SYSTEM PUBLIC
  ${PCL_INCLUDE_DIRS}
  ${LUA_INCLUDE_DIR})
target_link_libraries(autonomy_localization PUBLIC
  ${PCL_LIBRARIES}
  ${LUA_LIBRARIES})
target_compile_definitions(autonomy_localization PUBLIC
  PCL_NO_PRECOMPILE
  ${PCL_DEFINITIONS}
  $<$<BOOL:${OpenMP_CXX_FOUND}>:GRID_MAP_PCL_OPENMP_FOUND=1>
  $<$<TARGET_EXISTS:gRPC::grpc++_reflection>:AUTONOMY_HAVE_GRPC_REFLECTION=1>
  $<$<TARGET_EXISTS:opentelemetry-cpp::opentelemetry_trace>:AUTONOMY_HAVE_OTEL=1>)

# Optional ML backends (found by common).
if(BUILD_ONNXRUNTIME AND OnnxRuntime_FOUND)
  target_compile_definitions(autonomy_localization PUBLIC AUTONOMY_HAS_ONNXRUNTIME)
  target_include_directories(autonomy_localization SYSTEM PUBLIC ${OnnxRuntime_INCLUDE_DIRS})
  target_link_libraries(autonomy_localization PUBLIC ${OnnxRuntime_LIBRARIES})
endif()
if(BUILD_TENSORRT AND TensorRT_FOUND)
  target_compile_definitions(autonomy_localization PUBLIC AUTONOMY_HAS_TENSORRT)
  target_include_directories(autonomy_localization SYSTEM PUBLIC ${TensorRT_INCLUDE_DIRS})
  target_link_libraries(autonomy_localization PUBLIC ${TensorRT_LIBRARIES})
endif()

if(Ipopt_FOUND AND NOT TARGET Ipopt::Ipopt)
  target_link_libraries(autonomy_localization PUBLIC ${IPOPT_LIBRARIES})
endif()
if(foxglove-sdk_FOUND)
  target_link_libraries(autonomy_localization PUBLIC
    foxglove-sdk::foxglove_cpp_shared ZLIB::ZLIB)
endif()
if(BUILD_PROMETHEUS)
  target_compile_definitions(autonomy_localization PRIVATE USE_PROMETHEUS=1)
  target_link_libraries(autonomy_localization PRIVATE
    prometheus-cpp-core prometheus-cpp-pull)
endif()

# --- binary ------------------------------------------------------------------
set(_localization_main_deps
  autonomy
  glog::glog
  autonomy::cli11)
if(TARGET autonomy::localization_atlas)
  list(APPEND _localization_main_deps autonomy::localization_atlas)
endif()
autocmake_binary(autonomy.localization
  NO_EXPORT
  SOURCES localization_main.cpp
  DEPENDENCIES ${_localization_main_deps}
)

autocmake_binary(autonomy.ekf
  NO_EXPORT
  SOURCES fusion/odometry_fusion_main.cpp
  DEPENDENCIES autonomy_localization glog::glog autonomy::cli11)

autocmake_binary(autonomy.cartographer_benchmark
  NO_EXPORT
  SOURCES fusion/cartographer_benchmark_main.cpp
  DEPENDENCIES autonomy_localization glog::glog autonomy::cli11)

# --- tests -------------------------------------------------------------------
if(BUILD_TEST AND NOT BUILD_TESTING)
  set(BUILD_TESTING ON)
endif()
autocmake_test(localization.planar_ekf_test
  SOURCES fusion/planar_ekf_test.cpp
  DEPENDENCIES autonomy_localization)
autocmake_test(localization.odometry_fusion_node_test
  SOURCES fusion/odometry_fusion_node_test.cpp
  DEPENDENCIES autonomy_localization)
autocmake_test(localization.cartographer_occupancy_grid_test
  SOURCES cartographer/node/occupancy_grid_builder_test.cpp
  DEPENDENCIES autonomy_localization)
if(TARGET GTest::gmock)
  autocmake_test(localization.cartographer_visualization_test
    SOURCES cartographer/node/map_builder_visualization_test.cpp
    DEPENDENCIES autonomy_localization GTest::gmock)
endif()

# --- install -----------------------------------------------------------------
autocmake_install_share(localization
  CONF
  DAG_PATTERN "*.dag"
  LAUNCH_PATTERN "*.launch")
install(PROGRAMS tools/tune_cartographer.py
  DESTINATION share/autonomy/localization/tools)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/argus/config")
  install(DIRECTORY argus/config/
    DESTINATION share/autonomy/localization/conf/argus
    FILES_MATCHING
      PATTERN "*"
      PATTERN ".*" EXCLUDE)
endif()
