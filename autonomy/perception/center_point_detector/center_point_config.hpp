/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_CENTER_POINT_CONFIG_HPP_
#define AUTONOMY_PERCEPTION_CENTER_POINT_CONFIG_HPP_

#include <cstddef>
#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace centerpoint {

// Mirrors autoware::lidar_centerpoint::CenterPointConfig from
// autoware_universe/perception/autoware_lidar_centerpoint.
struct CenterPointConfig {
    // model bundle
    std::string encoder_path;
    std::string head_path;
    std::string backend = "onnx";
    std::string execution_provider = "cuda";

    // input
    std::vector<std::string> class_names{"CAR", "TRUCK", "BUS", "BICYCLE",
                                         "PEDESTRIAN"};
    std::size_t point_feature_size = 4;
    std::size_t max_point_in_voxel = 32;
    std::size_t max_voxel_size = 40000;
    float range_min_x = -76.8f;
    float range_min_y = -76.8f;
    float range_min_z = -4.0f;
    float range_max_x = 76.8f;
    float range_max_y = 76.8f;
    float range_max_z = 6.0f;
    float voxel_size_x = 0.32f;
    float voxel_size_y = 0.32f;
    // Informational: the base bundle uses one z layer covering the
    // full range; kept for parity with ml_package.param.yaml.
    float voxel_size_z = 10.0f;

    // network
    std::size_t downsample_factor = 1;
    std::size_t encoder_in_feature_size = 9;
    std::size_t encoder_out_feature_size = 32;

    // postprocess
    std::vector<float> distance_bin_upper_limits{50.0f, 90.0f, 121.0f, 200.0f};
    // Either one value per class (applied to every distance bucket) or
    // bucket-major [bucket][class] with size limits * class_size.
    std::vector<float> score_thresholds{};
    float circle_nms_dist_threshold = 0.5f;
    // One value per class, or a single value applied to every class.
    std::vector<float> yaw_norm_thresholds{0.3f, 0.3f, 0.3f, 0.3f, 0.0f};

    // derived
    std::size_t grid_size_x = 480;
    std::size_t grid_size_y = 480;
    float offset_x = -76.64f;
    float offset_y = -76.64f;
    std::size_t down_grid_size_x = 480;
    std::size_t down_grid_size_y = 480;

    std::size_t class_size() const {
        return class_names.size();
    }

    const std::string& ClassName(int label) const {
        static const std::string kUnknown = "UNKNOWN";
        if (label < 0 ||
            static_cast<std::size_t>(label) >= class_names.size()) {
            return kUnknown;
        }
        return class_names[static_cast<std::size_t>(label)];
    }

    void Derive() {
        grid_size_x = static_cast<std::size_t>((range_max_x - range_min_x) /
                                               voxel_size_x);
        grid_size_y = static_cast<std::size_t>((range_max_y - range_min_y) /
                                               voxel_size_y);
        offset_x = range_min_x + voxel_size_x / 2.0f;
        offset_y = range_min_y + voxel_size_y / 2.0f;
        down_grid_size_x = grid_size_x / downsample_factor;
        down_grid_size_y = grid_size_y / downsample_factor;
    }

    // Expands/validates the per-class tables so the postprocess and the
    // component can assume canonical sizes.
    bool Normalize(const char* name, std::string* error) {
        if (class_names.empty()) {
            *error = std::string(name) + ": class_names must not be empty";
            return false;
        }
        if (downsample_factor == 0) {
            *error = std::string(name) + ": downsample_factor must be > 0";
            return false;
        }
        const std::size_t classes = class_size();
        const std::size_t buckets = distance_bin_upper_limits.size();
        if (buckets == 0) {
            *error = std::string(name) +
                     ": distance_bin_upper_limits must not be empty";
            return false;
        }
        if (score_thresholds.empty()) {
            score_thresholds.assign(buckets * classes, 0.35f);
        } else if (score_thresholds.size() == classes) {
            std::vector<float> expanded(buckets * classes, 0.f);
            for (std::size_t b = 0; b < buckets; ++b) {
                for (std::size_t c = 0; c < classes; ++c) {
                    expanded[b * classes + c] = score_thresholds[c];
                }
            }
            score_thresholds.swap(expanded);
        } else if (score_thresholds.size() != buckets * classes) {
            *error = std::string(name) +
                     ": score_thresholds must be class_size or "
                     "buckets * class_size entries";
            return false;
        }
        if (yaw_norm_thresholds.empty()) {
            yaw_norm_thresholds.assign(classes, 0.0f);
        } else if (yaw_norm_thresholds.size() == 1) {
            yaw_norm_thresholds.assign(classes, yaw_norm_thresholds.front());
        } else if (yaw_norm_thresholds.size() != classes) {
            *error = std::string(name) +
                     ": yaw_norm_thresholds must be 1 or class_size entries";
            return false;
        }
        return true;
    }
};

struct CenterPointBox {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float length = 0.0f;
    float width = 0.0f;
    float height = 0.0f;
    float yaw = 0.0f;
    float vel_x = 0.0f;
    float vel_y = 0.0f;
    int label = 0;
    float score = 0.0f;
};

struct CenterPointStats {
    double preprocess_ms = 0.0;
    double encoder_ms = 0.0;
    double head_ms = 0.0;
    double postprocess_ms = 0.0;
    int num_points = 0;
    int num_voxels = 0;
    int num_raw_boxes = 0;
    int num_boxes = 0;
};

}  // namespace centerpoint
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_CENTER_POINT_CONFIG_HPP_
