/* Copyright 2026 The Openbot Authors. */
/**
 * @file observation_goal.hpp
 * @brief Versioned request for measured observations at a viewpoint.
 */
#pragma once

#include <cstdint>
#include <utility>
#include <vector>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_id.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"
#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Versioned request for measured observations at a viewpoint.
 */
struct ObservationGoal {
    // Session-local identity of this observation intent.
    std::uint64_t goal_id = 0;

    // Revision of the issued intent.
    std::uint64_t goal_version = 0;

    // Map coordinate-alignment epoch.
    std::uint64_t map_epoch = 0;

    // Coverage requirement revision used to select the intent.
    std::uint64_t coverage_revision = 0;

    // Unadjusted observation pose in the map frame.
    Pose2d original_pose;

    // World-grid region assigned to the intent.
    std::pair<int, int> region_id;

    // Sensing policy required for the observation.
    perception::SensorMode sensor_mode = perception::SensorMode::kRgbdOnly;

    // Requirements to be confirmed by actual sensor evidence.
    std::vector<CoverageId> required_coverage_units;

    // Required observation headings in radians.
    std::vector<double> required_views;

    // Maximum allowed displacement of the observation pose in meters.
    double allowed_translation = .3;

    // Maximum allowed heading adjustment in radians.
    double allowed_yaw_change = .3;

    // Minimum gain that an adjusted observation pose must preserve.
    double minimum_gain = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
