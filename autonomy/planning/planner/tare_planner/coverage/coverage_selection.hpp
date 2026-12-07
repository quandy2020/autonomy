/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_selection.hpp
 * @brief Predicted quality reserved by selected viewpoints.
 */
#pragma once

#include <map>
#include <utility>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_contribution.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Predicted raw maxima reserved by selected views, never measured evidence.
 */
struct CoverageSelection {
    // Raw ANY_SENSOR quality maxima in [0, 1].
    std::map<CoverageId, double> geometry;

    // Raw per-source maxima.
    std::map<std::pair<CoverageId, perception::SensorKind>, double> sources;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
