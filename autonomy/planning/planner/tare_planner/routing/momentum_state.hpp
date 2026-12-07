/* Copyright 2026 The Openbot Authors. */
/**
 * @file momentum_state.hpp
 * @brief Measured hysteresis state for relocation ordering.
 */
#pragma once

#include <optional>
#include <Eigen/Core>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Read-only momentum state for global relocation tie-breaking.
 */
struct MomentumState {
    // Whether reversal hysteresis currently biases relocation.
    bool active = false;

    // Consecutive reversal evidence counted toward activation.
    unsigned reversal_count = 0;

    // Consecutive stable-motion samples counted toward release.
    unsigned stable_count = 0;

    // Last usable relocation direction in the map plane.
    std::optional<Eigen::Vector2d> preferred_direction;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
