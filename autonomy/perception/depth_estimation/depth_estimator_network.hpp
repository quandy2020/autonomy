/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_NETWORK_HPP_
#define AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_NETWORK_HPP_

#include "autonomy/perception/depth_estimation/depth_estimator_config.hpp"

#include <memory>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace depthestimation {

// ONNX Runtime wrapper around the exported LingBot-Depth graph:
//   image  (1, 3, H, W) float32 RGB in [0, 1]
//   depth  (1, H, W)    float32 metres, 0 = invalid
//   depth_out (1, 1, H, W), mask_out (1, 1, H, W)
class DepthEstimatorNetwork
{
public:
    DepthEstimatorNetwork();
    ~DepthEstimatorNetwork();

    DepthEstimatorNetwork(const DepthEstimatorNetwork&) = delete;
    DepthEstimatorNetwork& operator=(const DepthEstimatorNetwork&) = delete;

    bool Load(const DepthEstimatorConfig& config, std::string* error);

    bool Run(const std::vector<float>& image, const std::vector<float>& depth,
             int height, int width, std::vector<float>* depth_out,
             std::vector<float>* mask_out, std::string* error);

    double last_infer_ms() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    DepthEstimatorConfig config_;
};

}  // namespace depthestimation
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_DEPTH_ESTIMATION_DEPTH_ESTIMATOR_NETWORK_HPP_
