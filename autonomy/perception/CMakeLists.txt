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
# autonomy/perception — perception stack
#
# Builds
#   autonomy_perception / autonomy::autonomy_perception
#   autonomy.perception
#   base_component / follow_component plugin targets
#
# Toggle
#   AUTONOMY_BUILD_PERCEPTION
#   BUILD_ONNXRUNTIME / BUILD_TENSORRT  (from common)
# -----------------------------------------------------------------------------

# --- sources -----------------------------------------------------------------
file(GLOB_RECURSE AUTONOMY_PERCEPTION_SRCS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
list(FILTER AUTONOMY_PERCEPTION_SRCS EXCLUDE REGEX "main\\.cpp$")
list(FILTER AUTONOMY_PERCEPTION_SRCS EXCLUDE REGEX "_test\\.cpp$")
list(FILTER AUTONOMY_PERCEPTION_SRCS EXCLUDE REGEX "/(engine|inference|models|tasks|behaviors)/")
list(FILTER AUTONOMY_PERCEPTION_SRCS EXCLUDE REGEX "/rose2/")

# Compiled once by autonomy_common in the common domain.
list(FILTER AUTONOMY_PERCEPTION_SRCS EXCLUDE REGEX "/data/(map_reader|sensor_observation|observation_buffer)\\.cpp$")
list(FILTER AUTONOMY_PERCEPTION_SRCS EXCLUDE REGEX "/observation/(lidar_observation_adapter|rgbd_observation_adapter|sensor_message_decoder|observation_ingress|native_sensor_messages|native_atlas_localization|native_observation_source|reader_retirement)\\.cpp$")

# --- library -----------------------------------------------------------------
autocmake_library(autonomy_perception
  SHARED
  NO_EXPORT
  SOURCES ${AUTONOMY_PERCEPTION_SRCS}
  INCLUDES
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_BINARY_DIR}
  DEPENDENCIES
    autonomy_common
    autolink
    automsgs
    autonomy_proto
    autonomy_transform
    autonomy_map
    $<TARGET_NAME_IF_EXISTS:autonomy_opencv>)
add_library(autonomy::perception ALIAS autonomy_perception)

# The SDK is discovered in the sibling autonomy/common directory. Its
# public target, not the sibling's find_package variables, advertises the
# backends that were actually compiled and carries their link dependencies.
get_target_property(_perception_network_features autonomy_common INTERFACE_COMPILE_DEFINITIONS)

# --- binary ------------------------------------------------------------------
autocmake_binary(autonomy.perception
  NO_EXPORT
  SOURCES perception_main.cpp
  DEPENDENCIES
    autonomy
    glog::glog
    autonomy::cli11
)

if("AUTONOMY_HAS_ONNXRUNTIME" IN_LIST _perception_network_features OR
   "AUTONOMY_HAS_TENSORRT" IN_LIST _perception_network_features)
  autocmake_library(perception_inference SHARED NO_EXPORT
    SOURCES inference/model_session.cpp inference/image_input.cpp inference/tensor_bundle.cpp
    INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
    DEPENDENCIES autonomy_common autonomy_proto
      $<TARGET_NAME_IF_EXISTS:autonomy_opencv>)
  autocmake_library(perception_core SHARED NO_EXPORT
    SOURCES engine/engine_component.cpp engine/task_pipeline.cpp engine/task_preview.cpp engine/options.cpp
      engine/binding.cpp models/model_registry.cpp tasks/task_registry.cpp
      models/yolo/yolo_model.cpp models/segformer/segformer_model.cpp
      models/sam2/sam2_model.cpp models/flashocc/flashocc_model.cpp
      models/boxer/boxer_model.cpp tasks/lifting/lifting_task.cpp
      tasks/scene_graph/room_geometry.cpp tasks/scene_graph/room_attribution.cpp tasks/room_segmentation/room_segmentation_task.cpp
      tasks/detection/detection_task.cpp tasks/instance_seg/instance_seg_task.cpp
      tasks/semantic_seg/semantic_seg_task.cpp tasks/classification/classification_task.cpp
      tasks/keypoint/keypoint_task.cpp tasks/obb/obb_task.cpp
      behaviors/tracking/association.cpp tasks/depth/depth_task.cpp models/moge/moge_model.cpp
    INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
    PRIVATE_DEPENDENCIES perception_inference autonomy_common autonomy_proto
      autolink automsgs autonomy_opencv)
  autocmake_binary(autonomy.perception_object NO_EXPORT
    SOURCES engine/object_inference_main.cpp
    DEPENDENCIES perception_core perception_inference autonomy_common autonomy_proto autolink)
  set_target_properties(perception_core PROPERTIES OUTPUT_NAME "base_component")
  if(BUILD_TEST OR BUILD_TESTING)
    set(_perception_saved_build_testing ${BUILD_TESTING})
    set(BUILD_TESTING ON)
    autocmake_test(autonomy.perception.base.component_test
      SOURCES engine/engine_component_test.cpp engine/options_test.cpp engine/task_preview_test.cpp
        engine/object_image_adapters_test.cpp models/sam2/sam2_image.cpp
        tasks/room_segmentation/rrce_image.cpp tasks/semantic_seg/semantic_seg_task_test.cpp
        tasks/depth/depth_task_test.cpp
      DEPENDENCIES perception_core autonomy_proto autolink automsgs autonomy_opencv)
    set(BUILD_TESTING ${_perception_saved_build_testing})
  endif()
  if(BUILD_TOOLS)
    autocmake_binary(autonomy.perception_object_client NO_EXPORT
      SOURCES engine/object_inference_client_main.cpp models/sam2/sam2_image.cpp
        tasks/room_segmentation/rrce_image.cpp
      DEPENDENCIES autonomy_proto autolink autonomy::cli11 autonomy_opencv)
    autocmake_binary(autonomy.perception_image_replay NO_EXPORT
      SOURCES engine/image_replay_main.cpp
      DEPENDENCIES autolink automsgs autonomy::cli11 autonomy_opencv)
  endif()
  if("AUTONOMY_HAS_ONNXRUNTIME" IN_LIST _perception_network_features)
    install(FILES conf/onnx_perception.autoviz conf/onnx_moge.autoviz conf/onnx_models_review.autoviz
      conf/perception_all_models.autoviz
      DESTINATION share/${PROJECT_NAME}/perception/conf)
    install(FILES models/yolo/yolo26.sha256 models/yolo/prepare_semantic_opset18.py
      DESTINATION share/${PROJECT_NAME}/perception/models/yolo)
  endif()
endif()

autocmake_library(perception_behaviors SHARED NO_EXPORT
  SOURCES behaviors/follow/follow_component.cpp behaviors/follow/options.cpp behaviors/follow/localizer.cpp
    behaviors/follow/grid.cpp behaviors/follow/planner.cpp
  INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
  PRIVATE_DEPENDENCIES autonomy autolink automsgs)

set_target_properties(perception_behaviors PROPERTIES OUTPUT_NAME "follow_component")

install(FILES data/boundary.ply DESTINATION share/${PROJECT_NAME}/perception/data)

# --- install -----------------------------------------------------------------
autocmake_install_share(perception
  CONF_PATTERN "*.pb.txt"
  DAG_PATTERN "*.dag"
  LAUNCH_PATTERN "*.launch")

install(PROGRAMS tools/depth_completion.py tools/person_reid.py
  DESTINATION share/${PROJECT_NAME}/perception/tools)
install(FILES tools/demo_config.py tools/image_message.py
  DESTINATION share/${PROJECT_NAME}/perception/tools)

# --- ROSE2 map-structure service (pure C++, automsgs, AutoLink) --------------
autocmake_library(perception_rose2 SHARED NO_EXPORT
  SOURCES rose2/map_structure.cpp
  INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
  DEPENDENCIES autonomy_common)

autocmake_binary(autonomy.perception_rose2 NO_EXPORT
  SOURCES rose2/rose2_service.cpp
  DEPENDENCIES perception_rose2 autolink automsgs glog::glog autonomy::cli11)

autocmake_binary(perception_rose2_client NO_EXPORT
  SOURCES rose2/rose2_client.cpp
  DEPENDENCIES perception_rose2 autolink automsgs glog::glog autonomy::cli11)

if(BUILD_TEST)
  # Root CMake keeps BUILD_TESTING cached OFF even when BUILD_TEST=ON, and
  # autocmake_test() keys off BUILD_TESTING. Enable it only around this target
  # so unrelated perception suites stay opt-in.
  set(_perception_saved_build_testing ${BUILD_TESTING})
  set(BUILD_TESTING ON)
  autocmake_test(autonomy.perception.rose2_test
    SOURCES rose2/rose2_service_test.cpp
    DEPENDENCIES perception_rose2 autolink automsgs)
  set(BUILD_TESTING ${_perception_saved_build_testing})
endif()

install(FILES
  rose2/maps/simona-house.pgm rose2/maps/simona-house.yaml
  rose2/maps/movecare_map.pgm rose2/maps/movecare_map.yaml
  DESTINATION share/${PROJECT_NAME}/perception/rose2/maps)
install(FILES rose2/README.md
  DESTINATION share/${PROJECT_NAME}/perception/rose2)
