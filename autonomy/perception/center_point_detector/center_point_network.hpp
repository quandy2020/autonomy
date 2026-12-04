/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_NETWORK_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_NETWORK_HPP_

#include "autonomy/perception/center_point_detector/center_point_config.hpp"
#include "autonomy/perception/center_point_detector/center_point_voxelizer.hpp"

#include <memory>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

struct HeadOutputs {
    std::vector<float> heatmap;
    std::vector<float> reg;
    std::vector<float> height;
    std::vector<float> dim;
    std::vector<float> rot;
    std::vector<float> vel;
};

// Two-graph CenterPoint deployment (Autoware model bundle). Implemented on the
// ONNX Runtime C++ API directly because the encoder declares two symbolic
// dimensions (num_voxels, num_max_points), which the shared Tensor helper
// intentionally rejects.
class CenterPointNetwork
{
public:
    CenterPointNetwork();
    ~CenterPointNetwork();

    bool Load(const CenterPointConfig& config, std::string* error);

    bool Run(const VoxelResult& voxels, HeadOutputs* outputs,
             CenterPointStats* stats, std::string* error);

    // Valid after Run(); exposed for parity tests.
    const std::vector<float>& pillar_features() const {
        return pillar_features_;
    }
    const std::vector<float>& spatial_features() const {
        return spatial_features_;
    }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    CenterPointConfig config_;
    std::vector<float> pillar_features_;
    std::vector<float> spatial_features_;
};

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_NETWORK_HPP_
