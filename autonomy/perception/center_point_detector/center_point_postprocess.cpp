/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/center_point_detector/center_point_postprocess.hpp"

#include <algorithm>
#include <cmath>

namespace autonomy {
namespace perception {
namespace centerpoint {
namespace {

float Sigmoid(float x) {
    return 1.0f / (1.0f + std::exp(-x));
}

}  // namespace

CenterPointPostprocess::CenterPointPostprocess(const CenterPointConfig& config)
    : config_(config) {}

void CenterPointPostprocess::CircleNms(std::vector<CenterPointBox>* boxes,
                                       float threshold) {
    if (boxes->empty()) {
        return;
    }
    std::stable_sort(boxes->begin(), boxes->end(),
                     [](const CenterPointBox& a, const CenterPointBox& b) {
                         return a.score > b.score;
                     });
    std::vector<CenterPointBox> kept;
    kept.reserve(boxes->size());
    const float threshold_sq = threshold * threshold;
    for (const auto& box : *boxes) {
        bool suppressed = false;
        for (const auto& other : kept) {
            const float dx = box.x - other.x;
            const float dy = box.y - other.y;
            if (dx * dx + dy * dy < threshold_sq) {
                suppressed = true;
                break;
            }
        }
        if (!suppressed) {
            kept.push_back(box);
        }
    }
    *boxes = std::move(kept);
}

bool CenterPointPostprocess::Run(const HeadOutputs& outputs,
                                 std::vector<CenterPointBox>* boxes,
                                 int* raw_count, std::string* error) const {
    const std::size_t grid_y = config_.down_grid_size_y;
    const std::size_t grid_x = config_.down_grid_size_x;
    const std::size_t cells = grid_y * grid_x;
    const std::size_t classes = config_.class_size();
    const std::vector<std::pair<const std::vector<float>*, std::size_t>>
        checks = {
            {&outputs.heatmap, cells * classes},
            {&outputs.reg, cells * 2},
            {&outputs.height, cells},
            {&outputs.dim, cells * 3},
            {&outputs.rot, cells * 2},
            {&outputs.vel, cells * 2},
        };
    for (const auto& check : checks) {
        if (check.first->size() != check.second) {
            *error = "head output size mismatch (expected " +
                     std::to_string(check.second) + ", got " +
                     std::to_string(check.first->size()) + ")";
            return false;
        }
    }

    const auto& heatmap = outputs.heatmap;
    const auto& reg = outputs.reg;
    const auto& height = outputs.height;
    const auto& dim = outputs.dim;
    const auto& rot = outputs.rot;
    const auto& vel = outputs.vel;
    const std::size_t limits = config_.distance_bin_upper_limits.size();

    boxes->clear();
    for (std::size_t yi = 0; yi < grid_y; ++yi) {
        for (std::size_t xi = 0; xi < grid_x; ++xi) {
            const std::size_t idx = yi * grid_x + xi;
            int label = -1;
            float best = -1.0f;
            for (std::size_t ci = 0; ci < classes; ++ci) {
                const float score = Sigmoid(heatmap[ci * cells + idx]);
                if (score > best) {
                    best = score;
                    label = static_cast<int>(ci);
                }
            }
            if (label < 0) {
                continue;
            }
            const float x = config_.voxel_size_x *
                                static_cast<float>(config_.downsample_factor) *
                                (static_cast<float>(xi) + reg[idx]) +
                            config_.range_min_x;
            const float y = config_.voxel_size_y *
                                static_cast<float>(config_.downsample_factor) *
                                (static_cast<float>(yi) + reg[cells + idx]) +
                            config_.range_min_y;
            const float radial = std::sqrt(x * x + y * y);
            int bucket = -1;
            for (std::size_t i = 0; i < limits; ++i) {
                if (radial < config_.distance_bin_upper_limits[i]) {
                    bucket = static_cast<int>(i);
                    break;
                }
            }
            if (bucket < 0 ||
                config_.score_thresholds.size() != limits * classes) {
                continue;
            }
            const float threshold =
                config_.score_thresholds[static_cast<std::size_t>(bucket) *
                                             classes +
                                         static_cast<std::size_t>(label)];
            if (best < threshold) {
                continue;
            }
            const float yaw_sin = rot[idx];
            const float yaw_cos = rot[cells + idx];
            const float yaw_norm =
                std::sqrt(yaw_sin * yaw_sin + yaw_cos * yaw_cos);
            if (yaw_norm <
                config_.yaw_norm_thresholds[static_cast<std::size_t>(label)]) {
                continue;
            }
            CenterPointBox box;
            box.label = label;
            box.score = best;
            box.x = x;
            box.y = y;
            box.z = height[idx];
            box.width = std::exp(dim[idx]);
            box.length = std::exp(dim[cells + idx]);
            box.height = std::exp(dim[2 * cells + idx]);
            box.yaw = std::atan2(yaw_sin, yaw_cos);
            box.vel_x = vel[idx];
            box.vel_y = vel[cells + idx];
            boxes->push_back(box);
        }
    }
    *raw_count = static_cast<int>(boxes->size());
    CircleNms(boxes, config_.circle_nms_dist_threshold);
    return true;
}

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy
