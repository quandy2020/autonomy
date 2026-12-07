/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_fusion.hpp
 * @brief Deduplicated quality improvement relative to measured coverage and selected views.
 */
#pragma once
#include <vector>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"

#include "autonomy/planning/planner/tare_planner/coverage/coverage_selection.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Pure gain operations that cannot modify the real coverage ledger.
 */
class CoverageFusion {
public:
    /**
     * @brief Maximum raw quality per stable unit; duplicate points/sources are never summed.
     * @throws std::invalid_argument If a category, source or raw quality is invalid.
     * @param[in] contributions Raw candidate quality by requirement and source.
     * @return Maximum contributed quality for each identity.
     */
    static std::map<CoverageId, double> Fuse(const std::vector<CoverageContribution>& contributions);
    /**
     * @brief Positive normalized improvement with optional ANY_SENSOR reservations.
     * @param[in] reference_scales Fixed positive scales for frontier, surface and direction.
     * Source-specific reservations require MarginalGain instead of this overload.
     * @param[in] state Measured requirement ledger used as the baseline.
     * @param[in] contributions Predicted quality contributed by the candidate.
     * @param[in] selected_union Reserved raw quality for requirements accepted by any source.
     * @return Weighted marginal gain over measured and reserved evidence.
     */
    static double Gain(const CoverageState& state,
                       const std::vector<CoverageContribution>& contributions,
                       const std::map<CoverageId, double>& selected_union = {},
                       const std::array<double, 3>& reference_scales = {1, 1, 1});
    /**
     * @brief Improvement over the maximum of measured and selected raw quality.
     * Normalize quality as min(1, raw / required_quality). ANY_SENSOR uses the best
     * source; PER_SENSOR averages improvement over independently required sources.
     * @throws std::invalid_argument If contributions, reservations or scales are invalid.
     * @param[in] state Measured requirement ledger used as the baseline.
     * @param[in] contributions Predicted quality contributed by the candidate.
     * @param[in] selected Predicted quality reserved by views already chosen.
     * @param[in] reference_scales Positive scales for frontier, surface and direction.
     * @return Weighted marginal gain over the measured and selected maxima.
     */
    static double MarginalGain(const CoverageState& state,
                       const std::vector<CoverageContribution>& contributions,
                       const CoverageSelection& selected,
                       const std::array<double, 3>& reference_scales = {1, 1, 1});
    /**
     * @brief Reserves predicted maxima without altering real evidence.
     * @throws std::invalid_argument Before mutation if any input/reservation is invalid.
     * @param[in] contributions Predicted quality contributed by the selected view.
     * @param[in,out] selected Reservation kept for subsequent gain estimates.
     */
    static void Accumulate(const std::vector<CoverageContribution>& contributions,
                           CoverageSelection& selected);
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
