/* Copyright 2026 The Openbot Authors. */

/**
 * @file coverage_evaluator.hpp
 * @brief Apply one measured sensor observation to the coverage ledger.
 */
#pragma once
#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"

#include "autonomy/planning/planner/tare_planner/coverage/coverage_realization.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Apply measured observations to stable coverage requirements.
 */
class CoverageEvaluator {
public:
    /**
     * @brief Match real sensor endpoints to requirements and confirm accepted
     * quality.
     * @param[in] observation Measured world-frame rays and source provenance.
     * @param[in] now Current time in the observation clock domain.
     * @param[in,out] coverage Session-owned measured coverage ledger.
     * @return Realized gain, confirmed count and matched evidence.
     */
    CoverageRealization Apply(const perception::SensorObservation& observation,
                              double now, CoverageState& coverage) const;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
