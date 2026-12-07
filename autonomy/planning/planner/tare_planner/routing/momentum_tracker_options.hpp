/* Copyright 2026 The Openbot Authors. */
/**
 * @file momentum_tracker_options.hpp
 * @brief Measured-motion thresholds and hysteresis settings.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Fixed measured-motion sampling and hysteresis policy.
 */
struct MomentumTrackerOptions {
    // Minimum measured displacement per sample.
    double sampling_distance =
        0.5;

    // Reversals must strictly exceed this.
    unsigned activation_count_threshold =
        4;

    // Stable samples must strictly exceed this.
    unsigned release_count_threshold =
        4;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
