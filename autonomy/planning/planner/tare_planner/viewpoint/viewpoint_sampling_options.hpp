/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_sampling_options.hpp
 * @brief Sampling work limits and physical cost estimates.
 */
#pragma once

#include <cstddef>
#include <optional>
#include <vector>
#include <automsgs/msgs/geometry_msgs/polygon.pb.h>
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Work limits and physical cost estimates for one sampling page.
 */
struct ViewpointSamplingOptions {
    // Coarse position spacing, in meters.
    double spacing = .6;

    // Compatibility setting; locality is selected by strategy.
    double local_radius = 5;

    // Translation speed for travel cost, in m/s.
    double nominal_speed = .4;

    // Rotation speed for turn cost, in rad/s.
    double angular_speed = .5;

    // Expected dwell at one view, in seconds.
    double observation_time = .5;

    // Extra footprint margin required for an executable view.
    double goal_clearance_reserve = .05;

    // Number of uniform executable direction samples.
    unsigned yaw_samples = 8;

    // Maximum positive-gain views returned.
    std::size_t maximum_candidates =
        512;

    // Maximum visibility predictions.
    std::size_t maximum_evaluations =
        8192;

    // Maximum slots checked, including skips.
    // One call must reach the known region
    // instead of ending in empty unknown corners.
    std::size_t maximum_examined =
        100000;

    // Broad-phase bounds for candidate enumeration.
    std::optional<perception::Bounds2d>
        allowed_region;

    // Authoritative closed candidate boundary.
    std::optional<::automsgs::msgs::geometry_msgs::Polygon>
        allowed_polygon;

    // Closed candidate exclusion polygons.
    std::vector<::automsgs::msgs::geometry_msgs::Polygon>
        no_go_areas;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
