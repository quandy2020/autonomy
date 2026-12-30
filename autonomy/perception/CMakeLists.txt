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
# autonomy/perception — yolo_detector / uast_tracker / room_segmentation
#
# Toggle
#   AUTONOMY_BUILD_PERCEPTION
#   BUILD_ONNXRUNTIME / BUILD_TENSORRT  (from common)
# -----------------------------------------------------------------------------

get_target_property(_perception_network_features autonomy_common INTERFACE_COMPILE_DEFINITIONS)

find_package(CURL REQUIRED)

if("AUTONOMY_HAS_ONNXRUNTIME" IN_LIST _perception_network_features OR
   "AUTONOMY_HAS_TENSORRT" IN_LIST _perception_network_features)
  autocmake_library(perception_inference SHARED NO_EXPORT
    SOURCES yolo_detector/inference/model_session.cpp
      yolo_detector/inference/image_input.cpp
      yolo_detector/inference/tensor_bundle.cpp
    INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
    DEPENDENCIES autonomy_common autonomy_proto
      $<TARGET_NAME_IF_EXISTS:autonomy_opencv>)
  autocmake_library(perception_core SHARED NO_EXPORT
    SOURCES
      yolo_detector/engine/engine_component.cpp
      yolo_detector/engine/task_pipeline.cpp
      yolo_detector/engine/task_preview.cpp
      yolo_detector/engine/options.cpp
      yolo_detector/engine/binding.cpp
      yolo_detector/models/model_registry.cpp
      yolo_detector/models/yolo/yolo_model.cpp
      yolo_detector/tasks/task_registry.cpp
      yolo_detector/tasks/detection/detection_task.cpp
      yolo_detector/tasks/instance_seg/instance_seg_task.cpp
      yolo_detector/tasks/semantic_seg/semantic_seg_task.cpp
      yolo_detector/tasks/classification/classification_task.cpp
      yolo_detector/tasks/keypoint/keypoint_task.cpp
      yolo_detector/tasks/obb/obb_task.cpp
      yolo_detector/tasks/depth/depth_task.cpp
      yolo_detector/tracking/association.cpp
      uast_tracker/uast_math.cpp
      uast_tracker/uast_network.cpp
      uast_tracker/uast_target_filter.cpp
      uast_tracker/uast_target_branch.cpp
      uast_tracker/uast_tracker.cpp
      uast_tracker/uast_tracker_component.cpp
      minicpm_tracker/minicpm_tracker_http.cpp
      minicpm_tracker/minicpm_tokenizer.cpp
      minicpm_tracker/minicpm_vision.cpp
      minicpm_tracker/minicpm_policy.cpp
      minicpm_tracker/minicpm_native.cpp
      minicpm_tracker/minicpm_tracker_component.cpp
      center_point_detector/center_point_cloud_adapter.cpp
      center_point_detector/center_point_voxelizer.cpp
      center_point_detector/center_point_network.cpp
      center_point_detector/center_point_postprocess.cpp
      center_point_detector/center_point_detector.cpp
      center_point_detector/center_point_detector_component.cpp
      depth_estimation/depth_image_adapter.cpp
      depth_estimation/depth_preprocess.cpp
      depth_estimation/depth_postprocess.cpp
      depth_estimation/depth_estimator_network.cpp
      depth_estimation/depth_estimator.cpp
      depth_estimation/depth_estimator_component.cpp
    INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
    PRIVATE_DEPENDENCIES perception_inference autonomy_common autonomy_proto
      autolink automsgs autonomy_opencv CURL::libcurl)
  set_target_properties(perception_core PROPERTIES OUTPUT_NAME "base_component")
  autocmake_library(perception_onboard SHARED NO_EXPORT
    SOURCES yolo_detector/yolo_detector_component.cpp
    INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
    PRIVATE_DEPENDENCIES perception_core perception_inference autonomy_common
      autonomy_proto autolink automsgs autonomy_opencv)
  set_target_properties(perception_onboard PROPERTIES OUTPUT_NAME "perception_onboard")

  foreach(_mod yolo_detector uast_tracker minicpm_tracker center_point_detector
          depth_estimation)
    install(DIRECTORY ${_mod}/conf/
      DESTINATION share/${PROJECT_NAME}/perception/conf
      FILES_MATCHING PATTERN "*.pb.txt")
    install(DIRECTORY ${_mod}/dag/
      DESTINATION share/${PROJECT_NAME}/perception/dag
      FILES_MATCHING PATTERN "*.dag")
    install(DIRECTORY ${_mod}/dag/
      DESTINATION share/${PROJECT_NAME}/perception/${_mod}/dag
      FILES_MATCHING PATTERN "*.dag")
    install(DIRECTORY ${_mod}/launch/
      DESTINATION share/${PROJECT_NAME}/perception/launch
      FILES_MATCHING PATTERN "*.launch")
    install(DIRECTORY ${_mod}/launch/
      DESTINATION share/${PROJECT_NAME}/perception/${_mod}/launch
      FILES_MATCHING PATTERN "*.launch")
  endforeach()
  install(FILES yolo_detector/README.md
    DESTINATION share/${PROJECT_NAME}/perception/yolo_detector)
  install(FILES minicpm_tracker/README.md
    DESTINATION share/${PROJECT_NAME}/perception/minicpm_tracker)
  install(FILES center_point_detector/models/base/pts_voxel_encoder.onnx
    center_point_detector/models/base/pts_backbone_neck_head.onnx
    center_point_detector/models/base/ml_package.param.yaml
    DESTINATION share/${PROJECT_NAME}/perception/center_point_detector/models/base OPTIONAL)
  install(FILES center_point_detector/testdata/kitti_000000.bin
    center_point_detector/testdata/fixture.bin
    center_point_detector/testdata/boxes.txt
    DESTINATION share/${PROJECT_NAME}/perception/center_point_detector/testdata OPTIONAL)
  install(FILES center_point_detector/README.md
    DESTINATION share/${PROJECT_NAME}/perception/center_point_detector)
  install(FILES center_point_detector/docs/center_point_bev.png
    center_point_detector/docs/center_point_component.png
    DESTINATION share/${PROJECT_NAME}/perception/center_point_detector/docs)
  install(PROGRAMS center_point_detector/scripts/verify.sh
    DESTINATION share/${PROJECT_NAME}/perception/center_point_detector/scripts)

  install(FILES depth_estimation/README.md
    DESTINATION share/${PROJECT_NAME}/perception/depth_estimation)
  install(PROGRAMS depth_estimation/scripts/verify.sh
    depth_estimation/scripts/export_onnx.py
    depth_estimation/scripts/make_fixture.py
    depth_estimation/scripts/eval_completion.py
    DESTINATION share/${PROJECT_NAME}/perception/depth_estimation/scripts)
  install(FILES depth_estimation/models/lingbot_depth_vitl14_640x480_t1610.onnx
    DESTINATION share/${PROJECT_NAME}/perception/depth_estimation/models OPTIONAL)
  install(FILES depth_estimation/testdata/rgb.png
    depth_estimation/testdata/raw_depth.png
    depth_estimation/testdata/raw_depth_sparse5.png
    depth_estimation/testdata/raw_depth_sparse1.png
    depth_estimation/testdata/raw_depth_scanline.png
    depth_estimation/testdata/fixture.bin
    DESTINATION share/${PROJECT_NAME}/perception/depth_estimation/testdata OPTIONAL)
  install(FILES depth_estimation/docs/depth_comparison.png
    depth_estimation/docs/depth_component.png
    depth_estimation/docs/depth_completion_sparse.png
    DESTINATION share/${PROJECT_NAME}/perception/depth_estimation/docs OPTIONAL)
  install(PROGRAMS minicpm_tracker/scripts/mock_server.py
    minicpm_tracker/scripts/real_policy_server.py
    minicpm_tracker/scripts/verify_model.py
    minicpm_tracker/scripts/export_policy_onnx.py
    minicpm_tracker/scripts/export_vision_onnx.py
    minicpm_tracker/scripts/export_tokenizer_bin.py
    minicpm_tracker/scripts/make_fixture.py
    minicpm_tracker/scripts/run_native.sh
    DESTINATION share/${PROJECT_NAME}/perception/minicpm_tracker/scripts)
  install(FILES minicpm_tracker/docs/minicpm_mock_preview.png
    minicpm_tracker/docs/minicpm_real_policy.png
    DESTINATION share/${PROJECT_NAME}/perception/minicpm_tracker/docs)
  install(FILES minicpm_tracker/models/dino_patch.onnx
    minicpm_tracker/models/siglip_patch.onnx
    minicpm_tracker/models/minicpm_policy.onnx
    minicpm_tracker/models/tokenizer.bin
    DESTINATION share/${PROJECT_NAME}/perception/minicpm_tracker/models OPTIONAL)
  install(FILES minicpm_tracker/testdata/sample_scene.png
    minicpm_tracker/testdata/fixture.bin
    DESTINATION share/${PROJECT_NAME}/perception/minicpm_tracker/testdata OPTIONAL)
  if(BUILD_TEST OR BUILD_TESTING)
    set(_perception_saved_build_testing ${BUILD_TESTING})
    set(BUILD_TESTING ON)
    autocmake_test(autonomy.perception.base.component_test
      SOURCES yolo_detector/engine/engine_component_test.cpp
        yolo_detector/engine/options_test.cpp
        yolo_detector/engine/task_preview_test.cpp
        yolo_detector/tasks/depth/depth_task_test.cpp
      DEPENDENCIES perception_core autonomy_proto autolink automsgs autonomy_opencv)
    autocmake_test(autonomy.perception.uast_tracker_test
      SOURCES uast_tracker/test/uast_tracker_test.cpp
        uast_tracker/uast_math.cpp uast_tracker/uast_network.cpp
        uast_tracker/uast_target_filter.cpp uast_tracker/uast_target_branch.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_opencv)
    autocmake_test(autonomy.perception.minicpm_tracker_test
      SOURCES minicpm_tracker/test/minicpm_tracker_test.cpp
        minicpm_tracker/minicpm_tracker_http.cpp
      DEPENDENCIES autonomy_common autonomy_opencv CURL::libcurl)
    autocmake_test(autonomy.perception.minicpm_native_test
      SOURCES minicpm_tracker/test/minicpm_native_test.cpp
        minicpm_tracker/minicpm_tokenizer.cpp
        minicpm_tracker/minicpm_vision.cpp
        minicpm_tracker/minicpm_policy.cpp
        minicpm_tracker/minicpm_native.cpp
        yolo_detector/inference/model_session.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_proto autonomy_opencv)
    autocmake_test(autonomy.perception.center_point_test
      SOURCES center_point_detector/test/center_point_test.cpp
        center_point_detector/center_point_cloud_adapter.cpp
        center_point_detector/center_point_voxelizer.cpp
        center_point_detector/center_point_network.cpp
        center_point_detector/center_point_postprocess.cpp
        center_point_detector/center_point_detector.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_proto autonomy_opencv)
    autocmake_test(autonomy.perception.depth_estimator_test
      SOURCES depth_estimation/test/depth_estimator_test.cpp
        depth_estimation/depth_image_adapter.cpp
        depth_estimation/depth_preprocess.cpp
        depth_estimation/depth_postprocess.cpp
        depth_estimation/depth_estimator_network.cpp
        depth_estimation/depth_estimator.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_proto autonomy_opencv)
    set(BUILD_TESTING ${_perception_saved_build_testing})
  endif()
  if(BUILD_TOOLS)
    autocmake_binary(autonomy.perception_image_replay NO_EXPORT
      SOURCES yolo_detector/engine/image_replay_main.cpp
      DEPENDENCIES autolink automsgs autonomy::cli11 autonomy_opencv)
    autocmake_binary(autonomy.perception_center_point_replay NO_EXPORT
      SOURCES center_point_detector/center_point_replay.cpp
        center_point_detector/center_point_voxelizer.cpp
        center_point_detector/center_point_network.cpp
        center_point_detector/center_point_postprocess.cpp
        center_point_detector/center_point_detector.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_opencv autonomy::cli11)
    autocmake_binary(autonomy.perception_depth_replay NO_EXPORT
      SOURCES depth_estimation/depth_replay.cpp
        depth_estimation/depth_image_adapter.cpp
        depth_estimation/depth_preprocess.cpp
        depth_estimation/depth_postprocess.cpp
        depth_estimation/depth_estimator_network.cpp
        depth_estimation/depth_estimator.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_opencv autonomy::cli11)
    autocmake_binary(autonomy.perception_uast_replay NO_EXPORT
      SOURCES uast_tracker/uast_offline_replay.cpp
        uast_tracker/uast_math.cpp uast_tracker/uast_network.cpp
        uast_tracker/uast_target_filter.cpp uast_tracker/uast_tracker.cpp
      DEPENDENCIES perception_inference autonomy_common autonomy_opencv autonomy::cli11)
  endif()
  if("AUTONOMY_HAS_ONNXRUNTIME" IN_LIST _perception_network_features)
    install(DIRECTORY yolo_detector/conf/
      DESTINATION share/${PROJECT_NAME}/perception/conf
      FILES_MATCHING PATTERN "*.autoviz")
    install(FILES yolo_detector/models/yolo/yolo26.sha256
      yolo_detector/models/yolo/prepare_semantic_opset18.py
      DESTINATION share/${PROJECT_NAME}/perception/yolo_detector/models/yolo)
    install(FILES uast_tracker/models/uast_track.onnx uast_tracker/models/target_template.png
      DESTINATION share/${PROJECT_NAME}/perception/uast_tracker/models)
    install(FILES uast_tracker/testdata/uast_track_fixture.bin
      DESTINATION share/${PROJECT_NAME}/perception/uast_tracker/testdata)
    install(FILES uast_tracker/README.md
      DESTINATION share/${PROJECT_NAME}/perception/uast_tracker)
  endif()
endif()

install(PROGRAMS yolo_detector/tools/depth_completion.py
  DESTINATION share/${PROJECT_NAME}/perception/tools)
install(FILES yolo_detector/tools/demo_config.py yolo_detector/tools/image_message.py
  DESTINATION share/${PROJECT_NAME}/perception/tools)

autocmake_library(perception_room_segmentation SHARED NO_EXPORT
  SOURCES room_segmentation/map_structure.cpp
  INCLUDES ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR}
  DEPENDENCIES autonomy_common)

autocmake_binary(autonomy.perception_room_segmentation NO_EXPORT
  SOURCES room_segmentation/room_segmentation_service.cpp
  DEPENDENCIES perception_room_segmentation autolink automsgs glog::glog autonomy::cli11)

autocmake_binary(perception_room_segmentation_client NO_EXPORT
  SOURCES room_segmentation/room_segmentation_client.cpp
  DEPENDENCIES perception_room_segmentation autolink automsgs glog::glog autonomy::cli11)

if(BUILD_TEST)
  set(_perception_saved_build_testing ${BUILD_TESTING})
  set(BUILD_TESTING ON)
  autocmake_test(autonomy.perception.room_segmentation_test
    SOURCES room_segmentation/room_segmentation_service_test.cpp
    DEPENDENCIES perception_room_segmentation autolink automsgs)
  set(BUILD_TESTING ${_perception_saved_build_testing})
endif()

install(FILES
  room_segmentation/maps/simona-house.pgm room_segmentation/maps/simona-house.yaml
  room_segmentation/maps/movecare_map.pgm room_segmentation/maps/movecare_map.yaml
  DESTINATION share/${PROJECT_NAME}/perception/room_segmentation/maps)
install(FILES room_segmentation/README.md
  DESTINATION share/${PROJECT_NAME}/perception/room_segmentation)

if(BUILD_TOOLS AND TARGET perception_core)
  autocmake_binary(autonomy.perception_uast_stub NO_EXPORT
    SOURCES uast_tracker/test/uast_stub_main.cpp
    DEPENDENCIES perception_core autonomy_common autonomy_proto autolink automsgs autonomy_opencv autonomy::cli11)
  target_include_directories(autonomy.perception_uast_stub PRIVATE
    ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR})
  autocmake_binary(autonomy.perception_minicpm_stub NO_EXPORT
    SOURCES minicpm_tracker/test/minicpm_stub_main.cpp
    DEPENDENCIES perception_core autonomy_common autonomy_proto autolink automsgs autonomy_opencv CURL::libcurl autonomy::cli11)
  target_include_directories(autonomy.perception_minicpm_stub PRIVATE
    ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR})
  autocmake_binary(autonomy.perception_center_point_stub NO_EXPORT
    SOURCES center_point_detector/test/center_point_stub_main.cpp
    DEPENDENCIES perception_core autonomy_common autonomy_proto autolink automsgs autonomy_opencv autonomy::cli11)
  target_include_directories(autonomy.perception_center_point_stub PRIVATE
    ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR})
  autocmake_binary(autonomy.perception_depth_stub NO_EXPORT
    SOURCES depth_estimation/test/depth_stub_main.cpp
    DEPENDENCIES perception_core autonomy_common autonomy_proto autolink automsgs autonomy_opencv)
  target_include_directories(autonomy.perception_depth_stub PRIVATE
    ${PROJECT_SOURCE_DIR} ${PROJECT_BINARY_DIR})
endif()
