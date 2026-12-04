/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/depth_estimation/depth_postprocess.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace autonomy {
namespace perception {
namespace depthestimation {

void RestoreDepth(const std::vector<float>& depth,
                  const std::vector<float>& mask, int height, int width,
                  const LetterboxInfo& box, float mask_threshold,
                  DepthResult* result) {
    const std::size_t expected = static_cast<std::size_t>(height) * width;
    if (depth.size() != expected || mask.size() != expected) {
        result->depth = cv::Mat();
        result->mask = cv::Mat();
        return;
    }
    cv::Mat depth_full(height, width, CV_32F, const_cast<float*>(depth.data()));
    cv::Mat mask_full(height, width, CV_32F, const_cast<float*>(mask.data()));
    const cv::Rect roi(box.offset_x, box.offset_y, box.new_width,
                       box.new_height);
    cv::Mat depth_crop = depth_full(roi).clone();
    cv::Mat mask_crop = mask_full(roi).clone();
    if (box.new_width != box.src_width || box.new_height != box.src_height) {
        cv::resize(depth_crop, depth_crop,
                   cv::Size(box.src_width, box.src_height), 0.0, 0.0,
                   cv::INTER_LINEAR);
        cv::resize(mask_crop, mask_crop,
                   cv::Size(box.src_width, box.src_height), 0.0, 0.0,
                   cv::INTER_NEAREST);
    }
    cv::Mat mask_u8;
    cv::compare(mask_crop, mask_threshold, mask_u8, cv::CMP_GT);
    result->mask = mask_u8;
    result->depth = depth_crop.clone();
    for (int y = 0; y < result->depth.rows; ++y) {
        float* depth_row = result->depth.ptr<float>(y);
        const std::uint8_t* mask_row = result->mask.ptr<std::uint8_t>(y);
        for (int x = 0; x < result->depth.cols; ++x) {
            if (mask_row[x] == 0 || !std::isfinite(depth_row[x]) ||
                depth_row[x] <= 0.0f) {
                depth_row[x] = 0.0f;
            }
        }
    }
}

cv::Mat ColorizeDepth(const cv::Mat& depth, float min_depth, float max_depth) {
    cv::Mat gray(depth.size(), CV_8U, cv::Scalar(0));
    const float span = std::max(1e-3f, max_depth - min_depth);
    for (int y = 0; y < depth.rows; ++y) {
        const float* src = depth.ptr<float>(y);
        std::uint8_t* dst = gray.ptr<std::uint8_t>(y);
        for (int x = 0; x < depth.cols; ++x) {
            if (!std::isfinite(src[x]) || src[x] <= 0.0f) {
                continue;
            }
            const float normalised =
                std::clamp((src[x] - min_depth) / span, 0.0f, 1.0f);
            dst[x] = static_cast<std::uint8_t>(normalised * 255.0f);
        }
    }
    cv::Mat colour;
    cv::applyColorMap(gray, colour, cv::COLORMAP_TURBO);
    colour.setTo(cv::Scalar(0, 0, 0), gray == 0);
    return colour;
}

void DrawCaption(cv::Mat* image, const std::string& text, int origin_x,
                 int origin_y, const cv::Scalar& colour) {
    if (image == nullptr || image->empty()) {
        return;
    }
    int baseline = 0;
    const double scale = 0.45;
    const cv::Size extent =
        cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &baseline);
    const cv::Rect box(origin_x, origin_y, extent.width + 8,
                       extent.height + baseline + 6);
    cv::rectangle(*image, box, cv::Scalar(0, 0, 0), cv::FILLED);
    cv::putText(*image, text,
                cv::Point(origin_x + 4, origin_y + 3 + extent.height),
                cv::FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv::LINE_AA);
}

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy
