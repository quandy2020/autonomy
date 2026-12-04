/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_estimator_component.hpp"

#include "autonomy/perception/depth_estimation/depth_image_adapter.hpp"

#include "autonomy/common/logging.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <string>

namespace autonomy {
namespace perception {
namespace depthestimation {

DepthEstimatorComponent::~DepthEstimatorComponent() {
    Clear();
}

bool DepthEstimatorComponent::Init() {
    if (!GetProtoConfig(&options_)) {
        AERROR << "DepthEstimation failed to load config";
        return false;
    }
    DepthEstimatorConfig config;
    config.model_path = options_.model_path();
    if (config.model_path.empty()) {
        AERROR << "DepthEstimation model_path is required";
        return false;
    }
    config.backend = options_.backend().empty() ? "onnx" : options_.backend();
    config.execution_provider = options_.execution_provider().empty()
                                    ? "cuda"
                                    : options_.execution_provider();
    if (options_.input_width() > 0) {
        config.input_width = static_cast<int>(options_.input_width());
    }
    if (options_.input_height() > 0) {
        config.input_height = static_cast<int>(options_.input_height());
    }
    if (options_.num_tokens() > 0) {
        config.num_tokens = static_cast<int>(options_.num_tokens());
    }
    if (options_.depth_scale() > 0.0f) {
        config.depth_scale = options_.depth_scale();
    }
    if (options_.max_depth() > 0.0f) {
        config.max_depth = options_.max_depth();
    }
    if (options_.min_depth() >= 0.0f) {
        config.min_depth = options_.min_depth();
    }
    if (options_.mask_threshold() > 0.0f) {
        config.mask_threshold = options_.mask_threshold();
    }

    estimator_ = std::make_unique<DepthEstimator>();
    std::string error;
    if (!estimator_->Init(config, &error)) {
        AERROR << "DepthEstimation init failed: " << error;
        estimator_.reset();
        return false;
    }
    frame_id_ = options_.frame_id().empty() ? "camera" : options_.frame_id();

    refined_writer_ = node_->CreateWriter<Image>(
        options_.refined_topic().empty() ? "/perception/depth_estimation/depth"
                                         : options_.refined_topic());
    frame_writer_ = node_->CreateWriter<proto::DepthEstimationFrame>(
        options_.frame_topic().empty() ? "/perception/depth_estimation/frame"
                                       : options_.frame_topic());
    if (!refined_writer_ || !frame_writer_) {
        AERROR << "DepthEstimation failed to create writers";
        Clear();
        return false;
    }
    if (options_.publish_mask()) {
        mask_writer_ = node_->CreateWriter<Image>(
            options_.mask_topic().empty() ? "/perception/depth_estimation/mask"
                                          : options_.mask_topic());
    }
    if (options_.publish_preview()) {
        preview_writer_ = node_->CreateWriter<Image>(
            options_.preview_topic().empty()
                ? "/perception/depth_estimation/preview"
                : options_.preview_topic());
    }
    AINFO << "DepthEstimation component ready: " << config.model_path;
    return true;
}

bool DepthEstimatorComponent::Proc(const std::shared_ptr<Image>& rgb,
                                   const std::shared_ptr<Image>& depth) {
    if (rgb == nullptr || depth == nullptr || estimator_ == nullptr) {
        return false;
    }
    std::string error;
    cv::Mat bgr;
    if (!DecodeColorImage(*rgb, &bgr, &error)) {
        AERROR << "DepthEstimation rgb decode failed: " << error;
        return false;
    }
    cv::Mat raw_depth;
    if (!DecodeDepthImage(*depth, estimator_->config().depth_scale, &raw_depth,
                          &error)) {
        AERROR << "DepthEstimation depth decode failed: " << error;
        return false;
    }
    if (raw_depth.size() != bgr.size()) {
        cv::resize(raw_depth, raw_depth, bgr.size(), 0.0, 0.0,
                   cv::INTER_NEAREST);
    }

    DepthResult result;
    if (!estimator_->Refine(bgr, raw_depth, &result, &error)) {
        AERROR << "DepthEstimation refine failed: " << error;
        return false;
    }
    Publish(*rgb, bgr, raw_depth, result);
    return true;
}

void DepthEstimatorComponent::Publish(const Image& rgb, const cv::Mat& bgr,
                                      const cv::Mat& raw_depth,
                                      const DepthResult& result) {
    const auto& stats = estimator_->stats();
    if (refined_writer_ && refined_writer_->HasReader()) {
        Image message;
        message.mutable_header()->CopyFrom(rgb.header());
        if (!frame_id_.empty()) {
            message.mutable_header()->set_frame_id(frame_id_);
        }
        EncodeDepthImage(result.depth, &message);
        refined_writer_->Write(message);
    }
    if (mask_writer_ && mask_writer_->HasReader()) {
        Image message;
        message.mutable_header()->CopyFrom(rgb.header());
        if (!frame_id_.empty()) {
            message.mutable_header()->set_frame_id(frame_id_);
        }
        EncodeMaskImage(result.mask, &message);
        mask_writer_->Write(message);
    }

    const uint32_t every = std::max<uint32_t>(1, options_.preview_every_n());
    if (preview_writer_ && preview_writer_->HasReader() &&
        ++frame_count_ % static_cast<int>(every) == 0) {
        cv::Mat preview = estimator_->RenderPreview(bgr, raw_depth, result);
        if (!preview.empty()) {
            Image message;
            message.mutable_header()->CopyFrom(rgb.header());
            if (!frame_id_.empty()) {
                message.mutable_header()->set_frame_id(frame_id_);
            }
            message.set_height(static_cast<uint32_t>(preview.rows));
            message.set_width(static_cast<uint32_t>(preview.cols));
            message.set_encoding("bgr8");
            message.set_is_bigendian(false);
            message.set_step(static_cast<uint32_t>(preview.cols * 3));
            message.set_data(preview.data,
                             static_cast<std::size_t>(preview.total()) * 3);
            preview_writer_->Write(message);
        }
    }
    if (frame_writer_ && frame_writer_->HasReader()) {
        proto::DepthEstimationFrame frame;
        frame.mutable_header()->CopyFrom(rgb.header());
        if (!frame_id_.empty()) {
            frame.mutable_header()->set_frame_id(frame_id_);
        }
        frame.set_preprocess_ms(stats.preprocess_ms);
        frame.set_infer_ms(stats.infer_ms);
        frame.set_postprocess_ms(stats.postprocess_ms);
        frame.set_input_width(static_cast<uint32_t>(stats.input_width));
        frame.set_input_height(static_cast<uint32_t>(stats.input_height));
        frame.set_sparse_ratio(stats.sparse_ratio);
        frame.set_refined_ratio(stats.refined_ratio);
        frame.set_min_depth(stats.min_depth);
        frame.set_max_depth(stats.max_depth);
        frame_writer_->Write(frame);
    }
}

void DepthEstimatorComponent::Clear() {
    refined_writer_.reset();
    mask_writer_.reset();
    preview_writer_.reset();
    frame_writer_.reset();
    estimator_.reset();
}

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

AUTOLINK_REGISTER_COMPONENT(
    autonomy::perception::depthestimation::DepthEstimatorComponent)
