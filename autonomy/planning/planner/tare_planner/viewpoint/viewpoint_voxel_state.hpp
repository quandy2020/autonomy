/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_voxel_state.hpp
 * @brief Stored measured state of a rolling field voxel.
 */
#pragma once

#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Stored state of one voxel in the rolling field.
 */
enum class ViewpointVoxelState : std::uint8_t {
    kUnknown = 0,
    kFree = 1,
    kOccupied = 2,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
