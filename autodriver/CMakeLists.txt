# Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Sensor driver package. This file builds libautodriver from autodriver/
# and the autodriver process. Chassis sources and vendor libraries are
# added from chassis/. A missing optional SDK does not fail configuration;
# those drivers stay compiled as stubs.

cmake_minimum_required(VERSION 3.20)

project(autodriver VERSION 0.2.0 LANGUAGES CXX)

# Installed autocmake, or the sibling source tree.
find_package(autocmake CONFIG QUIET)
if(NOT autocmake_FOUND)
  set(AUTOCMAKE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autocmake")
  include("${AUTOCMAKE_DIR}/Autocmake.cmake")
endif()

option(AUTODRIVER_BUILD_TEST "Build unit tests" ON)
option(AUTODRIVER_BUILD_EXAMPLES "Build example binaries" OFF)
option(AUTODRIVER_BUILD_DOCS "Build autodriver docs" OFF)
option(AUTODRIVER_WITH_REALSENSE "Build Intel RealSense camera/IMU drivers" ON)
option(AUTODRIVER_WITH_ORBBEC "Build Orbbec camera/pointcloud drivers" OFF)
option(AUTODRIVER_WITH_RPLIDAR "Build Slamtec RPLidar 2D lidar drivers" OFF)
option(AUTODRIVER_WITH_LIVOX "Build Livox 3D lidar drivers (SDK1+SDK2)" OFF)
option(AUTODRIVER_WITH_HESAI_SDK
  "Build the Hesai lidar plugin and link HesaiLidar_SDK_2.0 when found" OFF)
option(AUTODRIVER_WITH_JETAUTO "Build the JetAuto chassis plugin" OFF)
option(AUTODRIVER_WITH_L1W "Build the GENISOM ZSL-1W chassis plugin" OFF)
option(AUTODRIVER_WITH_GENISOM_L1W
  "Link official GENISOM ZSL-1W HighLevel SDK when the L1W plugin is built" OFF)

# autocmake_test follows BUILD_TESTING. autocmake_build() enables it,
# so turn it off here when unit tests are disabled.
if(DEFINED AUTODRIVER_BUILD_TEST AND NOT AUTODRIVER_BUILD_TEST)
  set(BUILD_TESTING OFF CACHE BOOL "Build tests" FORCE)
endif()
# Root CMake may keep BUILD_TESTING cached OFF even when BUILD_TEST /
# AUTODRIVER_BUILD_TEST is ON (see autonomy/common, control).
if(AUTODRIVER_BUILD_TEST AND NOT BUILD_TESTING)
  set(BUILD_TESTING ON)
endif()

autocmake_project()
autocmake_build(QUIT)

# Read by cmake/autodriver_version.cmake.
set(AUTODRIVER_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(AUTODRIVER_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/autodriver")

list(PREPEND CMAKE_MODULE_PATH
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake"
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/module")

include(${AUTODRIVER_ROOT_DIR}/cmake/autodriver_version.cmake)
autodriver_collect_git_version()

set(AUTODRIVER_DEFAULT_CONFIG_DIR "${AUTODRIVER_ROOT_DIR}/config")
file(MAKE_DIRECTORY "${AUTODRIVER_GENERATED_DIR}/conf")
configure_file(
  "${AUTODRIVER_ROOT_DIR}/config/conf.hpp.in"
  "${AUTODRIVER_GENERATED_DIR}/conf/conf.hpp"
  @ONLY)

# Find autolink. 
if(NOT TARGET autolink)
  find_package(autolink REQUIRED)
endif()

# Find automsgs. 
if(NOT TARGET automsgs)
  find_package(automsgs REQUIRED)
endif()

# Vendor SDK drivers are built as separate optional plugin .so libraries below
# (libautodriver_{orbbec,realsense,rplidar,livox,hesai}.so) and loaded on demand
# by SensorManager so libautodriver.so stays free of heavy vendor SDK linkage.
file(GLOB_RECURSE AUTODRIVER_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/autodriver/*.cpp")
list(FILTER AUTODRIVER_SOURCES EXCLUDE REGEX
  "/(camera/(realsense|orbbec)|lidar/(rplidar|livox|hesai))/.*\\.cpp$")

# When embedded under autonomy, skip export sets (siblings are not exported).
if(NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_AUTODRIVER_NO_EXPORT NO_EXPORT)
endif()

# Header-only YAML (vendored under autolink/thirdparty/fkYAML).
if(NOT TARGET fkYAML::fkYAML)
  set(FK_YAML_INSTALL OFF CACHE BOOL "" FORCE)
  add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/../autolink/thirdparty/fkYAML"
    "${CMAKE_CURRENT_BINARY_DIR}/_deps/fkYAML"
    EXCLUDE_FROM_ALL)
endif()

# Build the shared library.
autocmake_library(autodriver SHARED ${_AUTODRIVER_NO_EXPORT}
  SOURCES ${AUTODRIVER_SOURCES}
  DEPENDENCIES
    Threads::Threads
    Eigen3::Eigen
    fkYAML::fkYAML
    autolink
    automsgs)
set_target_properties(autodriver PROPERTIES SOVERSION "${AUTODRIVER_SOVERSION}")
# yaml-cpp compatible API backed by fkYAML lives in the umbrella tree:
#   <root>/autonomy/common/yaml.hpp  (+ yaml_cpp_shim/yaml-cpp/yaml.h)
target_include_directories(autodriver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/..>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../autonomy/common/yaml_cpp_shim>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  $<INSTALL_INTERFACE:include>)

# Hotplug. Leave AUTODRIVER_HAVE_UDEV undefined when libudev is absent.
find_library(UDEV_LIBRARY udev)
if(UDEV_LIBRARY)
  target_link_libraries(autodriver PRIVATE ${UDEV_LIBRARY})
  target_compile_definitions(autodriver PRIVATE AUTODRIVER_HAVE_UDEV)
endif()
target_link_libraries(autodriver PRIVATE ${CMAKE_DL_LIBS})

# ------------------------------------------------------------------------------
# Optional vendor sensor backend plugin libraries
# Loaded on demand by backend_plugin_loader.cpp (same pattern as chassis plugins).
# ------------------------------------------------------------------------------

# Each plugin .so is built only when its option is ON. A missing SDK still
# configures; that driver stays a stub inside the plugin.

# Orbbec plugin
if(AUTODRIVER_WITH_ORBBEC)
  autocmake_library(autodriver_orbbec SHARED ${_AUTODRIVER_NO_EXPORT}
    SOURCES
      autodriver/camera/orbbec/camera_info.cpp
      autodriver/camera/orbbec/device_hub.cpp
      autodriver/camera/orbbec/camera_driver.cpp
      autodriver/camera/orbbec/pointcloud_driver.cpp
    DEPENDENCIES autodriver)
  target_link_libraries(autodriver_orbbec PRIVATE autolink)
  set_target_properties(autodriver_orbbec PROPERTIES SOVERSION "${AUTODRIVER_SOVERSION}")
  autocmake_find(OrbbecSDK)
  if(OrbbecSDK_FOUND OR TARGET OrbbecSDK::OrbbecSDK)
    # Some Orbbec packages set the singular OrbbecSDK_LIBRARY only.
    if(NOT OrbbecSDK_LIBRARIES AND OrbbecSDK_LIBRARY)
      set(OrbbecSDK_LIBRARIES "${OrbbecSDK_LIBRARY}")
    endif()
    autocmake_link(autodriver_orbbec OrbbecSDK)
    target_compile_definitions(autodriver_orbbec PUBLIC AUTODRIVER_HAVE_ORBBEC)
  endif()
endif()

# RealSense plugin
if(AUTODRIVER_WITH_REALSENSE)
  autocmake_library(autodriver_realsense SHARED ${_AUTODRIVER_NO_EXPORT}
    SOURCES
      autodriver/camera/realsense/camera_info.cpp
      autodriver/camera/realsense/device_hub.cpp
    DEPENDENCIES autodriver)
  target_link_libraries(autodriver_realsense PRIVATE autolink)
  set_target_properties(autodriver_realsense PROPERTIES SOVERSION "${AUTODRIVER_SOVERSION}")
  autocmake_find(realsense2)
  if(realsense2_FOUND)
    target_sources(autodriver_realsense PRIVATE
      autodriver/camera/realsense/imu_driver.cpp
      autodriver/camera/realsense/camera_driver.cpp
      autodriver/camera/realsense/pointcloud_driver.cpp)
    autocmake_link(autodriver_realsense realsense2)
    target_compile_definitions(autodriver_realsense PUBLIC AUTODRIVER_HAVE_REALSENSE)
  endif()
endif()

# RPLidar 2D plugin
if(AUTODRIVER_WITH_RPLIDAR)
  autocmake_library(autodriver_rplidar SHARED ${_AUTODRIVER_NO_EXPORT}
    SOURCES
      autodriver/lidar/rplidar/serial_driver.cpp
      autodriver/lidar/rplidar/convert.cpp
    DEPENDENCIES autodriver)
  target_link_libraries(autodriver_rplidar PRIVATE autolink)
  set_target_properties(autodriver_rplidar PROPERTIES SOVERSION "${AUTODRIVER_SOVERSION}")
  autocmake_find(RplidarSDK PRIVATE)
  if(RplidarSDK_FOUND)
    autocmake_link(autodriver_rplidar PRIVATE RplidarSDK)
    target_compile_definitions(autodriver_rplidar PUBLIC AUTODRIVER_HAVE_RPLIDAR)
  endif()
endif()

# Livox 3D plugin
if(AUTODRIVER_WITH_LIVOX)
  autocmake_library(autodriver_livox SHARED ${_AUTODRIVER_NO_EXPORT}
    SOURCES
      autodriver/lidar/livox/driver.cpp
      autodriver/lidar/livox/sdk1_driver.cpp
      autodriver/lidar/livox/sdk2_driver.cpp
      autodriver/lidar/livox/convert.cpp
    DEPENDENCIES autodriver)
  target_link_libraries(autodriver_livox PRIVATE autolink)
  set_target_properties(autodriver_livox PROPERTIES SOVERSION "${AUTODRIVER_SOVERSION}")
  autocmake_find(LivoxSDK2 PRIVATE)
  if(LivoxSDK2_FOUND)
    autocmake_link(autodriver_livox PRIVATE LivoxSDK2)
    target_compile_definitions(autodriver_livox PUBLIC AUTODRIVER_HAVE_LIVOX_SDK2)
  endif()
  autocmake_find(LivoxSDK PRIVATE)
  if(LivoxSDK_FOUND)
    autocmake_link(autodriver_livox PRIVATE LivoxSDK)
    target_compile_definitions(autodriver_livox PUBLIC AUTODRIVER_HAVE_LIVOX_SDK1)
  endif()
endif()

# Hesai 3D plugin (XT32 UDP + HesaiLidar_SDK_2.0 when found)
if(AUTODRIVER_WITH_HESAI_SDK)
  autocmake_library(autodriver_hesai SHARED ${_AUTODRIVER_NO_EXPORT}
    SOURCES
      autodriver/lidar/hesai/calibration.cpp
      autodriver/lidar/hesai/convert.cpp
      autodriver/lidar/hesai/udp_driver.cpp
      autodriver/lidar/hesai/sdk_driver.cpp
    DEPENDENCIES autodriver)
  target_link_libraries(autodriver_hesai PRIVATE autolink)
  set_target_properties(autodriver_hesai PROPERTIES SOVERSION "${AUTODRIVER_SOVERSION}")
  autocmake_find(HesaiLidarSDK PRIVATE)
  if(HesaiLidarSDK_FOUND OR TARGET HesaiLidarSDK::hesai_sdk)
    if(TARGET HesaiLidarSDK::hesai_sdk)
      target_link_libraries(autodriver_hesai PRIVATE HesaiLidarSDK::hesai_sdk)
    else()
      autocmake_link(autodriver_hesai PRIVATE HesaiLidarSDK)
    endif()
    target_compile_definitions(autodriver_hesai PUBLIC AUTODRIVER_HAVE_HESAI_SDK)
  endif()
endif()

# Chassis drivers
add_subdirectory(chassis)

# Build the autodriver process.
autocmake_binary(autodriver_main
  SOURCES main.cpp options.cpp
  DEPENDENCIES autodriver)
set_target_properties(autodriver_main PROPERTIES OUTPUT_NAME autodriver)
foreach(_plugin autodriver_orbbec autodriver_realsense autodriver_rplidar
    autodriver_livox autodriver_hesai autodriver_jetauto autodriver_l1w)
  if(TARGET ${_plugin})
    add_dependencies(autodriver_main ${_plugin})
  endif()
endforeach()
target_include_directories(autodriver_main PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../autolink/thirdparty/CLI11/include)

# Build examples.
if(AUTODRIVER_BUILD_EXAMPLES)
  autocmake_binary(autodriver_demo
    SOURCES examples/demo_main.cpp
    DEPENDENCIES autodriver)
endif()

# Build unit tests.
if(AUTODRIVER_BUILD_TEST)
  autocmake_test(test_time_sync SOURCES test/test_time_sync.cpp DEPENDENCIES autodriver)
  autocmake_test(test_hub SOURCES test/test_hub.cpp DEPENDENCIES autodriver)
  autocmake_test(test_nmea0183 SOURCES test/test_nmea0183.cpp DEPENDENCIES autodriver)
  autocmake_test(test_wit_motion SOURCES test/test_wit_motion.cpp DEPENDENCIES autodriver)
  if(TARGET autodriver_realsense)
    autocmake_test(test_realsense SOURCES test/test_realsense.cpp DEPENDENCIES autodriver autodriver_realsense)
  endif()
  autocmake_test(test_config SOURCES test/test_config.cpp DEPENDENCIES autodriver)
  autocmake_test(test_config_loader SOURCES test/test_config_loader.cpp DEPENDENCIES autodriver)
  autocmake_test(test_manager SOURCES test/test_manager.cpp DEPENDENCIES autodriver)
  if(TARGET autodriver_hesai)
    add_dependencies(test_manager autodriver_hesai)
    target_compile_definitions(test_manager PRIVATE AUTODRIVER_HAS_HESAI_PLUGIN=1)
    autocmake_test(test_hesai_sdk_dispatch SOURCES test/test_hesai_sdk_dispatch.cpp DEPENDENCIES autodriver autodriver_hesai)
    autocmake_test(test_compensator_calibration SOURCES test/test_compensator_calibration.cpp DEPENDENCIES autodriver autodriver_hesai)
  endif()
  if(TARGET autodriver_hesai AND TARGET autodriver_livox)
    autocmake_test(test_stream_lidar_base SOURCES test/test_stream_lidar_base.cpp DEPENDENCIES autodriver autodriver_hesai autodriver_livox)
    target_link_options(test_stream_lidar_base PRIVATE -Wl,--no-as-needed)
  endif()
  autocmake_test(test_pose_feeder SOURCES test/test_pose_feeder.cpp DEPENDENCIES autodriver)
  autocmake_test(test_lidar_backend_registry SOURCES test/test_lidar_backend_registry.cpp DEPENDENCIES autodriver)
  if(TARGET autodriver_orbbec AND TARGET autodriver_realsense)
    autocmake_test(test_camera_backend_registry SOURCES test/test_camera_backend_registry.cpp DEPENDENCIES autodriver autodriver_orbbec autodriver_realsense)
    target_link_options(test_camera_backend_registry PRIVATE -Wl,--no-as-needed)
  endif()
  autocmake_test(test_chassis_backend_registry SOURCES test/test_chassis_backend_registry.cpp DEPENDENCIES autodriver)
  autocmake_test(test_chassis_abstractions SOURCES test/test_chassis_abstractions.cpp DEPENDENCIES autodriver)
  if(TARGET autodriver_jetauto)
    autocmake_test(test_jetauto_kinematics SOURCES test/test_jetauto_kinematics.cpp DEPENDENCIES autodriver autodriver_jetauto)
  endif()
  if(TARGET autodriver_l1w)
    autocmake_test(test_l1w_driver SOURCES test/test_l1w_driver.cpp DEPENDENCIES autodriver autodriver_l1w)
  endif()
  autocmake_test(test_joy_mapper SOURCES test/test_joy_mapper.cpp DEPENDENCIES autodriver)
  autocmake_test(test_canbus_skeleton SOURCES test/test_canbus_skeleton.cpp DEPENDENCIES autodriver)
  autocmake_test(test_skeleton_modules SOURCES test/test_skeleton_modules.cpp DEPENDENCIES autodriver)
  autocmake_test(test_icl1122_protocol SOURCES test/test_icl1122_protocol.cpp DEPENDENCIES autodriver)
endif()

# Each directory installs its own headers or data files.
add_subdirectory(autodriver)
add_subdirectory(config)
add_subdirectory(dag)
add_subdirectory(launch)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  autocmake_package()
endif()
