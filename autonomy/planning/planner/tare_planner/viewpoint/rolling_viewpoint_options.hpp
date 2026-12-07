/* Copyright 2026 The Openbot Authors. */
/**
 * @file rolling_viewpoint_options.hpp
 * @brief Fixed limits and rollover policy of the viewpoint field.
 */
#pragma once

#include <cstddef>
#include <Eigen/Core>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Fixed memory and rollover policy for the field.
 */
struct RollingViewpointFieldOptions {
    // Window dimensions in source voxels.
    Eigen::Vector3i dimensions{0, 0, 0};

    // Origin quantization in voxels.
    Eigen::Vector3i rollover_step{0, 0, 0};

    // Hard storage and update-work bound.
    std::size_t maximum_cells = 0;

    // Sparse-input admission bound.
    std::size_t maximum_input_voxels = 0;

    // Require an independently attested mapping barrier.
    bool require_mapping_synchronized = true;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
