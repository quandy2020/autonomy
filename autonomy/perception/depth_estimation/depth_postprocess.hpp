/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_POSTPROCESS_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_POSTPROCESS_HPP_

#include "autonomy/perception/depth_estimation/depth_preprocess.hpp"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace depthestimation {

struct DepthResult {
    cv::Mat depth;  // CV_32F metres, 0 where the mask rejects the pixel
    cv::Mat mask;   // CV_8U 0 / 255
};

// Crop the letterbox padding away, restore the source resolution and apply
// the confidence mask.
void RestoreDepth(const std::vector<float>& depth,
                  const std::vector<float>& mask, int height, int width,
                  const LetterboxInfo& box, float mask_threshold,
                  DepthResult* result);

// TURBO colour map over [min_depth, max_depth]; invalid pixels stay black.
cv::Mat ColorizeDepth(const cv::Mat& depth, float min_depth, float max_depth);

// Small text helper shared by the preview and the replay tool.
void DrawCaption(cv::Mat* image, const std::string& text, int origin_x,
                 int origin_y, const cv::Scalar& colour);

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_POSTPROCESS_HPP_
