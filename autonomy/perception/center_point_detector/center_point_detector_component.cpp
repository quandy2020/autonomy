/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_detector_component.hpp"

#include "autonomy/perception/center_point_detector/center_point_cloud_adapter.hpp"

#include "autonomy/common/logging.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace autonomy {
namespace perception {
namespace centerpoint {

CenterPointDetectorComponent::~CenterPointDetectorComponent() {
    Clear();
}

bool CenterPointDetectorComponent::Init() {
    if (!GetProtoConfig(&options_)) {
        AERROR << "CenterPoint failed to load config";
        return false;
    }
    CenterPointConfig config;
    config.encoder_path = options_.encoder_path();
    config.head_path = options_.head_path();
    if (config.encoder_path.empty() || config.head_path.empty()) {
        AERROR << "CenterPoint encoder_path/head_path are required";
        return false;
    }
    config.backend = options_.backend().empty() ? "onnx" : options_.backend();
    config.execution_provider = options_.execution_provider().empty()
                                    ? "cuda"
                                    : options_.execution_provider();
    if (options_.point_cloud_range_size() == 6) {
        config.range_min_x = static_cast<float>(options_.point_cloud_range(0));
        config.range_min_y = static_cast<float>(options_.point_cloud_range(1));
        config.range_min_z = static_cast<float>(options_.point_cloud_range(2));
        config.range_max_x = static_cast<float>(options_.point_cloud_range(3));
        config.range_max_y = static_cast<float>(options_.point_cloud_range(4));
        config.range_max_z = static_cast<float>(options_.point_cloud_range(5));
    }
    if (options_.voxel_size_size() == 3) {
        config.voxel_size_x = static_cast<float>(options_.voxel_size(0));
        config.voxel_size_y = static_cast<float>(options_.voxel_size(1));
        config.voxel_size_z = static_cast<float>(options_.voxel_size(2));
    }
    if (options_.max_voxel_size() > 0) {
        config.max_voxel_size = options_.max_voxel_size();
    }
    if (options_.max_point_in_voxel() > 0) {
        config.max_point_in_voxel = options_.max_point_in_voxel();
    }
    if (options_.downsample_factor() > 0) {
        config.downsample_factor = options_.downsample_factor();
    }
    if (options_.encoder_in_feature_size() > 0) {
        config.encoder_in_feature_size = options_.encoder_in_feature_size();
    }
    if (options_.class_names_size() > 0) {
        config.class_names.assign(options_.class_names().begin(),
                                  options_.class_names().end());
    }
    if (options_.distance_bin_upper_limits_size() > 0) {
        config.distance_bin_upper_limits.assign(
            options_.distance_bin_upper_limits().begin(),
            options_.distance_bin_upper_limits().end());
    }
    if (options_.score_thresholds_size() > 0) {
        config.score_thresholds.assign(options_.score_thresholds().begin(),
                                       options_.score_thresholds().end());
    }
    if (options_.yaw_norm_thresholds_size() > 0) {
        config.yaw_norm_thresholds.assign(
            options_.yaw_norm_thresholds().begin(),
            options_.yaw_norm_thresholds().end());
    }
    if (options_.circle_nms_dist_threshold() > 0.0f) {
        config.circle_nms_dist_threshold = options_.circle_nms_dist_threshold();
    }
    config.Derive();

    detector_ = std::make_unique<CenterPointDetector>();
    std::string error;
    if (!detector_->Init(config, &error)) {
        AERROR << "CenterPoint init failed: " << error;
        detector_.reset();
        return false;
    }
    frame_id_ = options_.frame_id().empty() ? "lidar" : options_.frame_id();

    detections_writer_ = node_->CreateWriter<Detection3DArray>(
        options_.detections_topic().empty()
            ? "/perception/center_point/detections"
            : options_.detections_topic());
    frame_writer_ = node_->CreateWriter<proto::CenterPointFrame>(
        options_.frame_topic().empty() ? "/perception/center_point/frame"
                                       : options_.frame_topic());
    if (!detections_writer_ || !frame_writer_) {
        AERROR << "CenterPoint failed to create writers";
        Clear();
        return false;
    }
    if (options_.publish_preview()) {
        preview_writer_ =
            node_->CreateWriter<Image>(options_.preview_topic().empty()
                                           ? "/perception/center_point/preview"
                                           : options_.preview_topic());
        if (!preview_writer_) {
            Clear();
            return false;
        }
    }
    AINFO << "CenterPoint detector ready: " << config.encoder_path;
    return true;
}

bool CenterPointDetectorComponent::Proc(
    const std::shared_ptr<PointCloud2>& cloud) {
    if (cloud == nullptr || detector_ == nullptr) {
        return false;
    }
    std::string error;
    int num_points = 0;
    if (!DecodePointCloud2(*cloud, &points_, &num_points, &error)) {
        AERROR << "CenterPoint decode failed: " << error;
        return false;
    }
    std::vector<CenterPointBox> boxes;
    if (!detector_->Detect(points_.data(), num_points, 4, &boxes, &error)) {
        AERROR << "CenterPoint inference failed: " << error;
        return false;
    }
    PublishDetections(*cloud, boxes);
    PublishFrame(*cloud, boxes);

    const uint32_t every = std::max<uint32_t>(1, options_.preview_every_n());
    if (preview_writer_ && ++frame_count_ % every == 0) {
        cv::Mat preview;
        detector_->RenderPreview(points_.data(), num_points, 4, boxes,
                                 &preview);
        Image image;
        image.mutable_header()->CopyFrom(cloud->header());
        if (!frame_id_.empty()) {
            image.mutable_header()->set_frame_id(frame_id_);
        }
        image.set_height(preview.rows);
        image.set_width(preview.cols);
        image.set_encoding("bgr8");
        image.set_step(preview.cols * 3);
        image.set_data(preview.data, preview.total() * 3);
        preview_writer_->Write(image);
    }
    return true;
}

void CenterPointDetectorComponent::PublishDetections(
    const PointCloud2& cloud, const std::vector<CenterPointBox>& boxes) {
    if (!detections_writer_ || !detections_writer_->HasReader()) {
        return;
    }
    Detection3DArray array;
    array.mutable_header()->CopyFrom(cloud.header());
    if (!frame_id_.empty()) {
        array.mutable_header()->set_frame_id(frame_id_);
    }
    for (const auto& box : boxes) {
        auto* det = array.add_detections();
        det->mutable_header()->CopyFrom(array.header());
        auto* bbox = det->mutable_bbox();
        bbox->mutable_center()->mutable_position()->set_x(box.x);
        bbox->mutable_center()->mutable_position()->set_y(box.y);
        bbox->mutable_center()->mutable_position()->set_z(box.z);
        bbox->mutable_center()->mutable_orientation()->set_w(
            std::cos(box.yaw * 0.5f));
        bbox->mutable_center()->mutable_orientation()->set_z(
            std::sin(box.yaw * 0.5f));
        bbox->mutable_size()->set_x(box.length);
        bbox->mutable_size()->set_y(box.width);
        bbox->mutable_size()->set_z(box.height);
        auto* result = det->add_results();
        result->mutable_hypothesis()->set_class_id(
            detector_->config().ClassName(box.label));
        result->mutable_hypothesis()->set_score(box.score);
    }
    detections_writer_->Write(array);
}

void CenterPointDetectorComponent::PublishFrame(
    const PointCloud2& cloud, const std::vector<CenterPointBox>& boxes) {
    if (!frame_writer_ || !frame_writer_->HasReader()) {
        return;
    }
    proto::CenterPointFrame frame;
    frame.mutable_header()->CopyFrom(cloud.header());
    if (!frame_id_.empty()) {
        frame.mutable_header()->set_frame_id(frame_id_);
    }
    const auto& stats = detector_->stats();
    frame.set_preprocess_ms(stats.preprocess_ms);
    frame.set_encoder_ms(stats.encoder_ms);
    frame.set_head_ms(stats.head_ms);
    frame.set_postprocess_ms(stats.postprocess_ms);
    frame.set_num_points(stats.num_points);
    frame.set_num_voxels(stats.num_voxels);
    frame.set_num_raw_boxes(stats.num_raw_boxes);
    for (const auto& box : boxes) {
        auto* out = frame.add_boxes();
        out->set_label(box.label);
        out->set_class_name(detector_->config().ClassName(box.label));
        out->set_x(box.x);
        out->set_y(box.y);
        out->set_z(box.z);
        out->set_length(box.length);
        out->set_width(box.width);
        out->set_height(box.height);
        out->set_yaw(box.yaw);
        out->set_vel_x(box.vel_x);
        out->set_vel_y(box.vel_y);
        out->set_score(box.score);
    }
    frame_writer_->Write(frame);
}

void CenterPointDetectorComponent::Clear() {
    detections_writer_.reset();
    frame_writer_.reset();
    preview_writer_.reset();
    detector_.reset();
}

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

AUTOLINK_REGISTER_COMPONENT(
    autonomy::perception::centerpoint::CenterPointDetectorComponent)
