/* Copyright 2026 The Openbot Authors. */
/**
 * @file exploration_region_status.hpp
 * @brief Measured scheduling status of an exploration region.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Scheduling state derived only from measured coverage requirements.
 */
enum class ExplorationRegionStatus {
    // Measured work is pending, or the empty state is awaiting confirmation.
    kExploring,

    // No measured work remained pending after the empty-state debounce.
    kCovered,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
