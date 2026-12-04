/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_estimator.hpp"

#include "autonomy/perception/depth_estimation/depth_preprocess.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace autonomy {
namespace perception {
namespace depthestimation {

bool DepthEstimator::Init(const DepthEstimatorConfig& config,
                          std::string* error) {
    config_ = config;
    if (!config_.Normalize("depth_estimator", error)) {
        return false;
    }
    return network_.Load(config_, error);
}

bool DepthEstimator::Refine(const cv::Mat& bgr, const cv::Mat& depth,
                            DepthResult* result, std::string* error) {
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        *error = "rgb image must be CV_8UC3";
        return false;
    }
    if (depth.empty() || depth.type() != CV_32F || depth.size() != bgr.size()) {
        *error = "depth map must be CV_32F and match the rgb size";
        return false;
    }
    stats_ = DepthEstimatorStats();
    const auto start = std::chrono::steady_clock::now();
    if (!Letterbox(bgr, config_.input_width, config_.input_height, &rgb_canvas_,
                   &rgb_box_)) {
        *error = "rgb letterbox failed";
        return false;
    }
    if (!Letterbox(depth, config_.input_width, config_.input_height,
                   &depth_canvas_, nullptr)) {
        *error = "depth letterbox failed";
        return false;
    }
    ToImageTensor(rgb_canvas_, &image_tensor_);
    ToDepthTensor(depth_canvas_, &depth_tensor_);
    stats_.preprocess_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start)
                               .count();

    if (!network_.Run(image_tensor_, depth_tensor_, config_.input_height,
                      config_.input_width, &depth_out_, &mask_out_, error)) {
        return false;
    }
    stats_.infer_ms = network_.last_infer_ms();

    const auto post_start = std::chrono::steady_clock::now();
    RestoreDepth(depth_out_, mask_out_, config_.input_height,
                 config_.input_width, rgb_box_, config_.mask_threshold, result);
    if (result->depth.empty() || result->mask.empty()) {
        *error = "depth restore failed";
        return false;
    }
    stats_.postprocess_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - post_start)
                                .count();
    stats_.input_width = bgr.cols;
    stats_.input_height = bgr.rows;

    int sparse = 0;
    for (int y = 0; y < depth.rows; ++y) {
        const float* row = depth.ptr<float>(y);
        for (int x = 0; x < depth.cols; ++x) {
            if (std::isfinite(row[x]) && row[x] > 0.0f) {
                ++sparse;
            }
        }
    }
    const float pixels = static_cast<float>(depth.total());
    stats_.sparse_ratio = pixels > 0.0f ? sparse / pixels : 0.0f;
    int kept = cv::countNonZero(result->mask);
    stats_.refined_ratio = pixels > 0.0f ? kept / pixels : 0.0f;
    double min_value = 0.0;
    double max_value = 0.0;
    cv::minMaxLoc(result->depth, &min_value, &max_value, nullptr, nullptr,
                  result->mask);
    stats_.min_depth = static_cast<float>(min_value);
    stats_.max_depth = static_cast<float>(max_value);
    return true;
}

cv::Mat DepthEstimator::RenderPreview(const cv::Mat& bgr,
                                      const cv::Mat& raw_depth,
                                      const DepthResult& result) const {
    if (bgr.empty() || result.depth.empty()) {
        return cv::Mat();
    }
    const int panel_height = 360;
    const double scale = static_cast<double>(panel_height) / bgr.rows;
    const int panel_width = std::max(1, static_cast<int>(bgr.cols * scale));
    cv::Mat panels[3];
    cv::resize(bgr, panels[0], cv::Size(panel_width, panel_height));
    panels[1] = ColorizeDepth(raw_depth, config_.min_depth, config_.max_depth);
    cv::resize(panels[1], panels[1], cv::Size(panel_width, panel_height));
    panels[2] =
        ColorizeDepth(result.depth, config_.min_depth, config_.max_depth);
    cv::resize(panels[2], panels[2], cv::Size(panel_width, panel_height));

    const int gap = 8;
    const int header = 28;
    cv::Mat strip(panel_height + header, panel_width * 3 + gap * 2, CV_8UC3,
                  cv::Scalar(0, 0, 0));
    for (int i = 0; i < 3; ++i) {
        panels[i].copyTo(strip(cv::Rect(i * (panel_width + gap), header,
                                        panel_width, panel_height)));
    }
    DrawCaption(&strip, "RGB", 6, header + 6, cv::Scalar(230, 230, 230));
    DrawCaption(&strip, "raw depth", panel_width + gap + 6, header + 6,
                cv::Scalar(230, 230, 230));
    DrawCaption(&strip, "LingBot-Depth", 2 * (panel_width + gap) + 6,
                header + 6, cv::Scalar(120, 220, 255));

    char line[256];
    std::snprintf(line, sizeof(line),
                  "LingBot-Depth  sparse=%.1f%%  refined=%.1f%%  "
                  "pre=%.1f infer=%.1f post=%.1f ms",
                  stats_.sparse_ratio * 100.0f, stats_.refined_ratio * 100.0f,
                  stats_.preprocess_ms, stats_.infer_ms, stats_.postprocess_ms);
    cv::putText(strip, line, cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
    return strip;
}

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy
