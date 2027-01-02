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
# autonomy/prediction — trajectory / intent prediction
#
# Builds
#   autonomy_prediction / autonomy::prediction
#   prediction_component / autonomy::prediction_component
#
# Toggle
#   AUTONOMY_BUILD_PREDICTION
# -----------------------------------------------------------------------------

# --- sources -----------------------------------------------------------------
file(GLOB_RECURSE AUTONOMY_PREDICTION_SRCS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
list(FILTER AUTONOMY_PREDICTION_SRCS EXCLUDE REGEX "main\\.cpp$")
list(FILTER AUTONOMY_PREDICTION_SRCS EXCLUDE REGEX "_test\\.cpp$")
list(FILTER AUTONOMY_PREDICTION_SRCS EXCLUDE REGEX "prediction_component\\.cpp$")

# --- library -----------------------------------------------------------------
autocmake_library(autonomy_prediction
  SHARED
  NO_EXPORT
  SOURCES ${AUTONOMY_PREDICTION_SRCS}
  INCLUDES
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_BINARY_DIR}
  DEPENDENCIES
    autonomy_common
    autonomy_proto)
add_library(autonomy::prediction ALIAS autonomy_prediction)

autocmake_library(prediction_component
  SHARED
  NO_EXPORT
  SOURCES prediction_component.cpp
  INCLUDES
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_BINARY_DIR}
  PRIVATE_DEPENDENCIES
    autonomy_prediction
    autolink
    automsgs)
set_target_properties(prediction_component PROPERTIES OUTPUT_NAME "prediction_component")

# --- install -----------------------------------------------------------------
autocmake_install_share(prediction
  CONF_PATTERN "*.pb.txt"
  DAG_PATTERN "*.dag"
  LAUNCH_PATTERN "*.launch")

# --- tests -------------------------------------------------------------------
if(BUILD_TEST AND NOT BUILD_TESTING)
  set(BUILD_TESTING ON)
endif()
autocmake_test(prediction.server_test
  SOURCES prediction_server_test.cpp
  DEPENDENCIES autonomy_prediction)
