/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_DETECTOR_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_DETECTOR_HPP_

#include "autonomy/perception/center_point_detector/center_point_config.hpp"
#include "autonomy/perception/center_point_detector/center_point_network.hpp"
#include "autonomy/perception/center_point_detector/center_point_postprocess.hpp"
#include "autonomy/perception/center_point_detector/center_point_voxelizer.hpp"

#include <opencv2/core.hpp>

#include <memory>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

class CenterPointDetector
{
public:
    CenterPointDetector() = default;

    bool Init(const CenterPointConfig& config, std::string* error);

    bool Detect(const float* points, int num_points, int point_stride,
                std::vector<CenterPointBox>* boxes, std::string* error);

    // Top-down view: lidar points in gray, detections as rotated rectangles.
    void RenderPreview(const float* points, int num_points, int point_stride,
                       const std::vector<CenterPointBox>& boxes,
                       cv::Mat* image) const;

    const CenterPointStats& stats() const {
        return stats_;
    }
    const CenterPointConfig& config() const {
        return config_;
    }

private:
    CenterPointConfig config_;
    std::unique_ptr<CenterPointVoxelizer> voxelizer_;
    CenterPointNetwork network_;
    std::unique_ptr<CenterPointPostprocess> postprocess_;
    CenterPointStats stats_;
    VoxelResult voxels_;
    HeadOutputs outputs_;
};

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_DETECTOR_HPP_
