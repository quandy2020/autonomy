/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_HPP_

#include "autonomy/perception/depth_estimation/depth_estimator_config.hpp"
#include "autonomy/perception/depth_estimation/depth_estimator_network.hpp"
#include "autonomy/perception/depth_estimation/depth_postprocess.hpp"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace depthestimation {

// RGB-D refinement: letterbox -> LingBot-Depth -> mask + restore resolution.
class DepthEstimator
{
public:
    bool Init(const DepthEstimatorConfig& config, std::string* error);

    // `bgr` is CV_8UC3, `depth` is CV_32F metres with 0 for missing pixels.
    bool Refine(const cv::Mat& bgr, const cv::Mat& depth, DepthResult* result,
                std::string* error);

    // RGB | raw depth | refined depth strip with the timing header.
    cv::Mat RenderPreview(const cv::Mat& bgr, const cv::Mat& raw_depth,
                          const DepthResult& result) const;

    const DepthEstimatorConfig& config() const {
        return config_;
    }
    const DepthEstimatorStats& stats() const {
        return stats_;
    }

private:
    DepthEstimatorConfig config_;
    DepthEstimatorNetwork network_;
    DepthEstimatorStats stats_;
    std::vector<float> image_tensor_;
    std::vector<float> depth_tensor_;
    std::vector<float> depth_out_;
    std::vector<float> mask_out_;
    cv::Mat rgb_canvas_;
    cv::Mat depth_canvas_;
    LetterboxInfo rgb_box_;
};

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_HPP_
