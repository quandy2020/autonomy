/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_realization.hpp
 * @brief Measured coverage updates produced from one observation.
 */
#pragma once

#include <cstddef>
#include <string>
#include <vector>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_contribution.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Measured coverage updates produced from one observation.
 */
struct CoverageRealization {
    // Quality improvement confirmed by this observation.
    double realized_gain = 0;

    // Number of requirements with improved measured quality.
    std::size_t confirmed_units = 0;

    // Matched quality contributions submitted to the measured ledger.
    std::vector<CoverageContribution> evidence;

    // Diagnostic summary of the observation result.
    std::string reason;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
