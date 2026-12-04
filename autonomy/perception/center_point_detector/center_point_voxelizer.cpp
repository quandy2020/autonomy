/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_voxelizer.hpp"

#include <algorithm>
#include <cmath>

namespace autonomy {
namespace perception {
namespace centerpoint {

CenterPointVoxelizer::CenterPointVoxelizer(const CenterPointConfig& config)
    : config_(config) {
    const std::size_t cells = config_.grid_size_x * config_.grid_size_y;
    counts_.assign(cells, 0);
    cell_points_.assign(cells * config_.max_point_in_voxel, -1);
}

bool CenterPointVoxelizer::Run(const float* points, int num_points,
                               int point_stride, VoxelResult* result,
                               std::string* error) {
    if (points == nullptr || num_points <= 0) {
        if (error != nullptr)
            *error = "empty point cloud";
        return false;
    }
    if (point_stride < static_cast<int>(config_.point_feature_size)) {
        if (error != nullptr) {
            *error = "point stride smaller than x,y,z,intensity";
        }
        return false;
    }
    std::fill(counts_.begin(), counts_.end(), 0);

    const float min_x = config_.range_min_x;
    const float min_y = config_.range_min_y;
    const float inv_voxel_x = 1.0f / config_.voxel_size_x;
    const float inv_voxel_y = 1.0f / config_.voxel_size_y;
    const int grid_x = static_cast<int>(config_.grid_size_x);
    const int grid_y = static_cast<int>(config_.grid_size_y);
    const int max_points = static_cast<int>(config_.max_point_in_voxel);
    const int max_voxels = static_cast<int>(config_.max_voxel_size);

    for (int i = 0; i < num_points; ++i) {
        const float* p = points + static_cast<std::size_t>(i) * point_stride;
        const float x = p[0];
        const float y = p[1];
        const float z = p[2];
        if (!(x >= config_.range_min_x && x < config_.range_max_x &&
              y >= config_.range_min_y && y < config_.range_max_y &&
              z >= config_.range_min_z && z < config_.range_max_z)) {
            continue;
        }
        int ix = static_cast<int>(std::floor((x - min_x) * inv_voxel_x));
        int iy = static_cast<int>(std::floor((y - min_y) * inv_voxel_y));
        ix = std::clamp(ix, 0, grid_x - 1);
        iy = std::clamp(iy, 0, grid_y - 1);
        const int cell = (grid_x - 1 - ix) * grid_y + iy;
        const int count = counts_[cell];
        if (count >= max_points) {
            continue;
        }
        cell_points_[static_cast<std::size_t>(cell) * max_points + count] = i;
        counts_[cell] = count + 1;
    }

    result->features.clear();
    result->coords.clear();
    result->counts.clear();
    result->features.reserve(static_cast<std::size_t>(max_voxels) * max_points *
                             config_.encoder_in_feature_size);
    result->coords.reserve(static_cast<std::size_t>(max_voxels) * 3);
    result->counts.reserve(static_cast<std::size_t>(max_voxels));

    const std::size_t feature_size = config_.encoder_in_feature_size;
    for (int cell = 0; cell < grid_x * grid_y; ++cell) {
        const int count = std::min(counts_[cell], max_points);
        if (count <= 0) {
            continue;
        }
        if (static_cast<int>(result->counts.size()) >= max_voxels) {
            break;
        }
        const int inverted = cell / grid_y;
        const int iy = cell % grid_y;
        const int ix = grid_x - 1 - inverted;

        float sum_x = 0.0f;
        float sum_y = 0.0f;
        float sum_z = 0.0f;
        const int* indices =
            cell_points_.data() + static_cast<std::size_t>(cell) * max_points;
        for (int k = 0; k < count; ++k) {
            const float* p =
                points + static_cast<std::size_t>(indices[k]) * point_stride;
            sum_x += p[0];
            sum_y += p[1];
            sum_z += p[2];
        }
        const float inv = 1.0f / static_cast<float>(count);
        const float mean_x = sum_x * inv;
        const float mean_y = sum_y * inv;
        const float mean_z = sum_z * inv;
        const float cell_offset_x =
            config_.offset_x + static_cast<float>(ix) * config_.voxel_size_x;
        const float cell_offset_y =
            config_.offset_y + static_cast<float>(iy) * config_.voxel_size_y;

        const std::size_t base = result->features.size();
        result->features.resize(
            base + static_cast<std::size_t>(max_points) * feature_size, 0.0f);
        for (int k = 0; k < count; ++k) {
            const float* p =
                points + static_cast<std::size_t>(indices[k]) * point_stride;
            float* dst = result->features.data() + base +
                         static_cast<std::size_t>(k) * feature_size;
            dst[0] = p[0];
            dst[1] = p[1];
            dst[2] = p[2];
            dst[3] = p[3];
            dst[4] = p[0] - mean_x;
            dst[5] = p[1] - mean_y;
            dst[6] = p[2] - mean_z;
            dst[7] = p[0] - cell_offset_x;
            dst[8] = p[1] - cell_offset_y;
        }
        result->coords.push_back(0);
        result->coords.push_back(iy);
        result->coords.push_back(ix);
        result->counts.push_back(count);
    }
    result->num_voxels = static_cast<int>(result->counts.size());
    return true;
}

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy
