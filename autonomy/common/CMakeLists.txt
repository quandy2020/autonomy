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
# autonomy/common — shared utilities
#
# Builds
#   autonomy_common / autonomy::common
#
# Toggle
#   AUTONOMY_BUILD_COMMON
#   BUILD_ONNXRUNTIME / BUILD_TENSORRT / BUILD_GRPC
# -----------------------------------------------------------------------------

# --- dependencies ------------------------------------------------------------
option(BUILD_ONNXRUNTIME "ONNX Runtime" ON)
option(BUILD_TENSORRT "TensorRT" OFF)
autocmake_find(OnnxRuntime PRIVATE QUIET)
autocmake_find(TensorRT PRIVATE QUIET)
autocmake_find(CUDAToolkit PRIVATE QUIET)
autocmake_find(Ipopt PRIVATE QUIET)
autocmake_find(gRPC PRIVATE QUIET CONFIG)
if(NOT gRPC_FOUND)
  autocmake_find(gRPC PRIVATE QUIET)
endif()
# network/detail/preprocess needs OpenCV.
# Prefer /usr/local OpenCV 5 when present: FBow is typically built against it, and
# mixing system OpenCV 4 DNN (protobuf 3.12) with autonomy's protobuf 3.19 fatal-
# aborts at load ("Version verification failed in .../modules/dnn/versions.pb.cc").
if(NOT OpenCV_FOUND)
  set(_autonomy_opencv5_dir /usr/local/lib/cmake/opencv5)
  set(_autonomy_opencv4_dir /usr/lib/x86_64-linux-gnu/cmake/opencv4)
  if(EXISTS "${_autonomy_opencv5_dir}/OpenCVConfig.cmake")
    set(OpenCV_DIR "${_autonomy_opencv5_dir}" CACHE PATH "OpenCV config dir" FORCE)
    find_package(OpenCV QUIET)
  elseif(EXISTS "${_autonomy_opencv4_dir}/OpenCVConfig.cmake")
    set(OpenCV_DIR "${_autonomy_opencv4_dir}" CACHE PATH "OpenCV config dir" FORCE)
    find_package(OpenCV 4 QUIET)
  endif()
endif()
if(NOT OpenCV_FOUND)
  autocmake_find(OpenCV REQUIRED PRIVATE)
endif()
if(NOT TARGET autonomy_opencv)
  add_library(autonomy_opencv INTERFACE)
  target_include_directories(autonomy_opencv SYSTEM INTERFACE
    $<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>)
  target_link_libraries(autonomy_opencv INTERFACE ${OpenCV_LIBS})
endif()
message(STATUS "autonomy_common: OpenCV ${OpenCV_VERSION} (OpenCV_DIR=${OpenCV_DIR})")

# --- sources -----------------------------------------------------------------
file(GLOB_RECURSE AUTONOMY_COMMON_SRCS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "main\\.cpp$")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "_test\\.cpp$")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "lua_parameter_dictionary\\.cpp$")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "configuration_file_resolver\\.cpp$")

if(NOT BUILD_GRPC)
  list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/async_grpc/")
endif()
if(NOT Ipopt_FOUND)
  list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/optimization/ipopt/")
endif()

# Network backends are opt-in; keep Engine / preprocess / tensor core always.
# Drop only unused backend implementations, then re-add when enabled.
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/network/backend/onnx/")
list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/network/backend/tensorrt/")
if(BUILD_ONNXRUNTIME AND OnnxRuntime_FOUND)
  file(GLOB_RECURSE _onnx
    "${CMAKE_CURRENT_SOURCE_DIR}/network/backend/onnx/*.cpp")
  list(APPEND AUTONOMY_COMMON_SRCS ${_onnx})
endif()
if(BUILD_TENSORRT AND TensorRT_FOUND)
  file(GLOB_RECURSE _trt
    "${CMAKE_CURRENT_SOURCE_DIR}/network/backend/tensorrt/*.cpp")
  list(APPEND AUTONOMY_COMMON_SRCS ${_trt})
endif()

if(AUTONOMY_VERSION_CPP)
  list(FILTER AUTONOMY_COMMON_SRCS EXCLUDE REGEX "/version\\.cpp$")
  list(APPEND AUTONOMY_COMMON_SRCS "${AUTONOMY_VERSION_CPP}")
  set_source_files_properties("${AUTONOMY_VERSION_CPP}" PROPERTIES GENERATED TRUE)
endif()

# DAQP sources compiled as C++ in autonomy::common::math::miqp.
file(GLOB AUTONOMY_DAQP_SRCS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/math/miqp/*.cpp")
list(FILTER AUTONOMY_DAQP_SRCS EXCLUDE REGEX "/solver\\.cpp$")
set_source_files_properties(${AUTONOMY_DAQP_SRCS} PROPERTIES
  COMPILE_DEFINITIONS "PROFILING")

# --- library -----------------------------------------------------------------
autocmake_library(autonomy_common
  SHARED
  NO_EXPORT
  SOURCES ${AUTONOMY_COMMON_SRCS}
  INCLUDES
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_BINARY_DIR})
add_library(autonomy::common ALIAS autonomy_common)

# yaml-cpp compatible API backed by fkYAML (autonomy/common/yaml.hpp).
# The shim dir keeps legacy `#include <yaml-cpp/yaml.h>` call sites compiling;
# consumers get it transitively. Targets that use YAML::* without linking
# autonomy_common should link `autonomy::yaml` (or fkYAML::fkYAML plus the
# include dirs from that target).
target_include_directories(autonomy_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/yaml_cpp_shim>)

target_link_libraries(autonomy_common PUBLIC
  protobuf::libprotobuf
  automsgs
  Eigen3::Eigen
  Ceres::ceres
  autonomy::fkYAML
  glog::glog
  autonomy::cli11
  autolink
  Threads::Threads
  nlohmann_json::nlohmann_json
  autonomy_opencv
  $<TARGET_NAME_IF_EXISTS:Ipopt::Ipopt>
  $<$<BOOL:${BUILD_GRPC}>:grpc++>
  $<$<BOOL:${BUILD_GRPC}>:grpc>
  $<$<AND:$<BOOL:${BUILD_GRPC}>,$<TARGET_EXISTS:gRPC::grpc++_reflection>>:gRPC::grpc++_reflection>
  $<TARGET_NAME_IF_EXISTS:CUDA::cudart>)

target_compile_definitions(autonomy_common PUBLIC
  $<$<AND:$<BOOL:${BUILD_GRPC}>,$<TARGET_EXISTS:gRPC::grpc++_reflection>>:AUTONOMY_HAVE_GRPC_REFLECTION=1>)

if(BUILD_ONNXRUNTIME AND OnnxRuntime_FOUND)
  target_compile_definitions(autonomy_common PUBLIC AUTONOMY_HAS_ONNXRUNTIME)
  target_include_directories(autonomy_common SYSTEM PUBLIC ${OnnxRuntime_INCLUDE_DIRS})
  target_link_libraries(autonomy_common PUBLIC ${OnnxRuntime_LIBRARIES})
  # Install-tree binaries use RUNPATH $ORIGIN/../lib. setup.bash puts that
  # directory on LD_LIBRARY_PATH, which wins over the build-tree .deps RUNPATH
  # on libautonomy_common.so, so the ONNX Runtime SONAME must live there.
  get_filename_component(_ort_libdir "${OnnxRuntime_LIBRARY}" DIRECTORY)
  install(DIRECTORY "${_ort_libdir}/"
    DESTINATION lib
    FILES_MATCHING
      PATTERN "libonnxruntime.so*"
      PATTERN "libonnxruntime_providers_shared.so")
endif()
if(BUILD_TENSORRT AND TensorRT_FOUND)
  target_compile_definitions(autonomy_common PUBLIC AUTONOMY_HAS_TENSORRT)
  target_include_directories(autonomy_common SYSTEM PUBLIC ${TensorRT_INCLUDE_DIRS})
  target_link_libraries(autonomy_common PUBLIC ${TensorRT_LIBRARIES})
endif()

if(Ipopt_FOUND AND NOT TARGET Ipopt::Ipopt)
  target_link_libraries(autonomy_common PUBLIC ${IPOPT_LIBRARIES})
endif()

# Root CMake keeps BUILD_TESTING cached OFF even when BUILD_TEST=ON.
if(BUILD_TEST AND NOT BUILD_TESTING)
  set(BUILD_TESTING ON)
endif()
autocmake_test(common.factory_test
  SOURCES factory_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.function_traits_test
  SOURCES function_traits_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.euler_angles_zxy_test
  SOURCES math/euler_angles_zxy_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.matrix_test
  SOURCES math/matrix_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.matrix_operations_test
  SOURCES math/matrix_operations_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.random_test
  SOURCES math/random_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.aaboxkdtree2d_test
  SOURCES math/aaboxkdtree2d_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.motion_model.differential_motion_model_test
  SOURCES motion_model/differential_motion_model_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.motion_model.linear_motion_model_test
  SOURCES motion_model/linear_motion_model_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.motion_model.stationary_motion_model_test
  SOURCES motion_model/stationary_motion_model_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.state_vector.generic_state_test
  SOURCES state_vector/generic_state_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.state_vector.variables_test
  SOURCES state_vector/variables_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.yaml_test
  SOURCES yaml_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.string_util_test
  SOURCES string_util_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.lru_cache_test
  SOURCES lru_cache_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.fixed_ratio_sampler_test
  SOURCES fixed_ratio_sampler_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.endian_test
  SOURCES endian_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.time_util_test
  SOURCES time_util_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.angle_test
  SOURCES math/angle_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.math_test
  SOURCES math/math_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.aabox2d_test
  SOURCES math/aabox2d_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.box2d_test
  SOURCES math/box2d_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.line_segment2d_test
  SOURCES math/line_segment2d_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.polygon2d_test
  SOURCES math/polygon2d_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.polynomial_test
  SOURCES math/polynomial_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.transform.rigid_transform_test
  SOURCES transform/rigid_transform_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.bezier_test
  SOURCES math/bezier_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.bspline_test
  SOURCES math/bspline_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.steering_test
  SOURCES math/steering_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.steering_fresnel_test
  SOURCES math/steering_fresnel_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.steering_clothoid_circle_test
  SOURCES math/steering_clothoid_circle_test.cpp
  DEPENDENCIES autonomy_common)
autocmake_test(common.math.steering_jacobian_test
  SOURCES math/steering_jacobian_test.cpp
  DEPENDENCIES autonomy_common)