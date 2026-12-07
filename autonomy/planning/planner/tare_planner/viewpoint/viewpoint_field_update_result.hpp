/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_field_update_result.hpp
 * @brief Diagnostics for one rolling field update.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_update_status.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Diagnostics for one field update attempt.
 */
struct ViewpointFieldUpdateResult {
    ViewpointFieldUpdateStatus status =
        ViewpointFieldUpdateStatus::kRejectedInvalid;

    // Published geometry generation.
    std::uint64_t generation = 0;

    // Accepted sparse voxel count.
    std::size_t measured_voxels = 0;

    // Changed states in an unchanged layout.
    std::size_t changed_voxels = 0;

    // Coordinate identity required a hard reset.
    bool epoch_reset = false;

    // The rolling window origin changed.
    bool rolled = false;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
