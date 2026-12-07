/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_contribution.hpp
 * @brief Raw coverage quality contributed by a sensor.
 */
#pragma once

#include "autonomy/planning/planner/tare_planner/coverage/coverage_id.hpp"
#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Raw quality contribution; neither normalized completion nor probability.
 */
struct CoverageContribution {
    // Requirement to which the contribution applies.
    CoverageId id;

    // Observation source.
    perception::SensorKind sensor = perception::SensorKind::kRgbd;

    // Raw quality in [0, 1], before task-target normalization.
    double quality = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
