/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_VOXELIZER_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_VOXELIZER_HPP_

#include "autonomy/perception/center_point_detector/center_point_config.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

struct VoxelResult {
    // (num_voxels, max_point_in_voxel, encoder_in_feature_size)
    std::vector<float> features;
    // (num_voxels, 3) as (z, y, x) to match the Autoware scatter kernel
    std::vector<int32_t> coords;
    // (num_voxels) points per voxel that were actually encoded
    std::vector<int32_t> counts;
    int num_voxels = 0;
};

// CPU port of generateVoxels_random / generateBaseFeatures / generateFeatures
// from autoware_lidar_centerpoint (CUDA kernels). Points are processed in
// input order, so results are deterministic and match the numpy reference.
class CenterPointVoxelizer
{
public:
    explicit CenterPointVoxelizer(const CenterPointConfig& config);

    bool Run(const float* points, int num_points, int point_stride,
             VoxelResult* result, std::string* error);

private:
    CenterPointConfig config_;
    std::vector<int32_t> counts_;
    std::vector<int32_t> cell_points_;
};

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_VOXELIZER_HPP_
