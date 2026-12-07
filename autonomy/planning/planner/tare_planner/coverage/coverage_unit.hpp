/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_unit.hpp
 * @brief Geometry, policy and measured quality of one requirement.
 */
#pragma once

#include <array>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_id.hpp"
#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief One requirement whose evidence is populated only by actual observations.
 */
struct CoverageUnit {
    // Stable requirement identity.
    CoverageId id;

    // World-space target, in meters.
    perception::Vec3 center;

    // Surface normal; zero permits any incidence direction.
    perception::Vec3 normal;

    // Surface area or standardized coverage units.
    double area = 1;

    // Nonnegative task priority.
    double weight = 1;

    // Ray matching tolerance, in meters.
    double tolerance = 0.1;

    // Required raw quality in (0, 1].
    double required_quality = 0.8;

    // Zero: either source; otherwise each set source.
    perception::SensorMask required_sensors = 0;

    // Raw measured maxima: LiDAR, RGB-D.
    std::array<double, 2> observed_quality{0, 0};

    // Accepted evidence times, in seconds.
    std::array<double, 2> observed_stamp{0, 0};

    // Any required source is below its quality target.
    bool pending = true;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
