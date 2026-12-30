cmake_minimum_required(VERSION 3.20)

project(argus LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)
option(ARGUS_BUILD_MESSAGE_ADAPTERS "Build optional AutoMsgs protocol conversions" OFF)
option(ARGUS_BUILD_APPLICATIONS "Build ROS-free SLAM applications" ON)
option(ARGUS_BUILD_VISUAL_SLAM "Build the ORB visual and visual-inertial SLAM pipeline (GPLv3)" OFF)
option(ARGUS_USE_GTSAM "Use GTSAM ISAM2 for Voxel-SLAM pose-graph" ON)
option(ARGUS_BUILD_VENDORED_GTSAM
  "Build thirdparty/gtsam when system GTSAM is missing" ON)

if(ARGUS_USE_GTSAM)
  find_package(GTSAM QUIET)
  if(NOT GTSAM_FOUND AND NOT TARGET gtsam AND NOT TARGET GTSAM::gtsam)
    set(ARGUS_BUILD_VENDORED_GTSAM ON CACHE BOOL
      "Build thirdparty/gtsam when system GTSAM is missing" FORCE)
  endif()
  add_subdirectory(thirdparty)
endif()

if(ARGUS_BUILD_MESSAGE_ADAPTERS)
  # Argus keeps protobuf messages at the system boundary, while the SLAM core
  # uses its own PCL-free sensor types. Prefer an installed AutoMsgs package;
  # when building this checkout directly, use the adjacent source package.
  find_package(automsgs CONFIG QUIET)
  if(NOT TARGET automsgs::automsgs AND NOT TARGET automsgs::core AND NOT TARGET automsgs)
    set(_argus_automsgs_source "${CMAKE_CURRENT_SOURCE_DIR}/../automsgs")
    if(NOT EXISTS "${_argus_automsgs_source}/CMakeLists.txt")
      message(FATAL_ERROR "AutoMsgs is required. Install AutoMsgs or provide ../automsgs.")
    endif()
    set(AUTOMSGS_BUILD_TOOLS OFF)
    set(AUTOMSGS_BUILD_PYTHON OFF)
    set(AUTOMSGS_BUILD_EXAMPLES OFF)
    set(AUTOMSGS_BUILD_TESTS OFF)
    add_subdirectory("${_argus_automsgs_source}" "${CMAKE_CURRENT_BINARY_DIR}/automsgs")
  endif()

  if(TARGET automsgs::automsgs)
    set(ARGUS_AUTOMSGS_TARGET automsgs::automsgs)
  elseif(TARGET automsgs::core)
    set(ARGUS_AUTOMSGS_TARGET automsgs::core)
  elseif(TARGET automsgs)
    set(ARGUS_AUTOMSGS_TARGET automsgs)
  else()
    message(FATAL_ERROR "AutoMsgs was found but did not export a usable CMake target.")
  endif()
endif()

add_subdirectory(argus)
if(ARGUS_BUILD_APPLICATIONS)
  add_subdirectory(app)
endif()

if(TARGET voxel_slam_message_adapter)
  add_library(argus INTERFACE)
  target_link_libraries(argus INTERFACE voxel_slam_message_adapter)
  add_library(Argus::argus ALIAS argus)
endif()
