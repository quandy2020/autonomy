/* Copyright 2026 The Openbot Authors. */
/**
 * @file observation_quality.hpp
 * @brief Source quality modifiers used for visibility predictions.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Source quality modifiers used for visibility predictions.
 */
struct ObservationQuality {
    // Fraction of valid measurements expected from the sensor.
    double valid_fraction = 1;

    // Quality multiplier from localization reliability.
    double localization_weight = 1;

    // Quality multiplier from platform motion.
    double motion_weight = 1;

    // Quality multiplier reflecting historical observation reliability.
    double history_weight = 1;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
