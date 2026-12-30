# Copyright 2026 The Openbot Authors (duyongquan)
#
# Autoviz — standalone Qt visualizer; depends on sibling autolink + automsgs only.
#
#   cmake -B build && cmake --build build --target autoviz_app
#   libautoviz (autoviz::core) + thin bin/autoviz (target autoviz_app)

cmake_minimum_required(VERSION 3.20)
project(autoviz VERSION 0.1.0 LANGUAGES CXX C)

# Ogre 1.12.x headers rely on pre-C++20 std::allocator / SharedPtr semantics.
# Keep autoviz directory scope at C++17 even inside a C++20 umbrella super-build.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(AUTOVIZ_BUILD_WIDGET_TESTS "Build the Autoviz widget QtTest suite" OFF)
option(AUTOVIZ_BUILD_CORE_TESTS "Build the Autoviz core + headless UI test suite" OFF)
option(AUTOVIZ_BUILD_WIDGET_GALLERY
  "Build the Autoviz widget component gallery" OFF)

# Qt 6.2 is the Ubuntu 22.04 baseline. WebSocket subprotocol negotiation
# uses QWebSocketHandshakeOptions on Qt >= 6.4 and a request-header fallback
# on 6.2. Inside the autonomy super-build autoviz is an optional companion:
# skip it with an actionable warning instead of failing the whole configure.
# A standalone `cmake -B build` keeps the hard requirement below because
# there the visualizer is what was explicitly requested.
if(NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  find_package(Qt6 QUIET COMPONENTS Core)
  if(NOT Qt6_FOUND)
    message(WARNING
      "autoviz: Qt6 not found. Skipping the autoviz companion; pass "
      "-DBUILD_AUTOVIZ=OFF to hide this warning, or install Qt >= 6.2.")
    return()
  elseif(Qt6_VERSION VERSION_LESS 6.2)
    message(WARNING
      "autoviz: found Qt ${Qt6_VERSION}, but autoviz requires Qt >= 6.2. "
      "Skipping the autoviz companion; pass -DBUILD_AUTOVIZ=OFF to hide "
      "this warning, or install Qt >= 6.2.")
    return()
  endif()
endif()

find_package(autocmake CONFIG QUIET)
if(NOT autocmake_FOUND)
  set(AUTOCMAKE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autocmake")
  include("${AUTOCMAKE_DIR}/Autocmake.cmake")
endif()

include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/Functions.cmake")
autoviz_setup()
autoviz_embed_siblings()

autocmake_project()
autocmake_find(Qt6 REQUIRED PRIVATE VERSION 6.2
  COMPONENTS Core Gui Widgets OpenGLWidgets OpenGL Xml Svg Network WebSockets)
autocmake_build(QUIT)

autoviz_collect_sources()
autocmake_library(autoviz SHARED
  NO_EXPORT
  SOURCES
    ${AUTOVIZ_SOURCES}
    ${AUTOVIZ_HEADERS}
    ${AUTOVIZ_RECORDER_SOURCES}
    ${AUTOVIZ_ROOT}/resources/autoviz.qrc
    ${AUTOVIZ_ROOT}/styles/styles.qrc
  INCLUDES ${AUTOVIZ_ROOT}
  DEPENDENCIES automsgs autolink)
autoviz_finalize_library(autoviz)

if(TARGET autonomy_proto AND AUTONOMY_BUILD_LOCALIZATION)
  find_package(ZLIB REQUIRED)
  target_compile_definitions(autoviz PRIVATE AUTOVIZ_HAS_CARTOGRAPHER=1)
  target_include_directories(autoviz PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_BINARY_DIR})
  target_link_libraries(autoviz PRIVATE autonomy_proto ZLIB::ZLIB)
endif()

autocmake_binary(autoviz_app
  NO_EXPORT
  OUTPUT_NAME autoviz
  SOURCES ${AUTOVIZ_SRC_ROOT}/main.cpp
  DEPENDENCIES autoviz)
if(AUTONOMY_BUILD_COVERAGE)
  target_compile_definitions(autoviz PRIVATE AUTONOMY_BUILD_COVERAGE=1)
  target_link_libraries(autoviz_app PRIVATE autonomy_proto)
  target_include_directories(autoviz PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_BINARY_DIR})
  target_link_libraries(autoviz PRIVATE autonomy_proto)
endif()
target_link_libraries(autoviz_app PRIVATE
  Qt6::Core Qt6::Gui Qt6::Widgets glog::glog)

if(AUTOVIZ_BUILD_WIDGET_TESTS OR AUTOVIZ_BUILD_CORE_TESTS)
  enable_testing()
  add_subdirectory(test)
endif()

if(AUTOVIZ_BUILD_WIDGET_GALLERY)
  add_executable(autoviz_widget_gallery
    examples/widget_gallery_main.cpp)
  target_include_directories(autoviz_widget_gallery PRIVATE ${AUTOVIZ_ROOT})
  target_link_libraries(autoviz_widget_gallery PRIVATE
    autoviz Qt6::Core Qt6::Gui Qt6::Widgets)
endif()

autoviz_install_desktop_assets()
autocmake_package()
autoviz_print_summary()
