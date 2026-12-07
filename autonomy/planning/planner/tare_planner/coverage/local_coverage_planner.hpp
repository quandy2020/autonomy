/* Copyright 2026 The Openbot Authors. */
/**
 * @file local_coverage_planner.hpp
 * @brief Deterministic diversified greedy selection of local coverage views.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint.hpp"

#include "autonomy/planning/planner/tare_planner/coverage/local_coverage_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Selects useful views without constructing or ordering navigation
 * routes.
 */
class LocalCoveragePlanner
{
public:
    /**
     * @brief Selects one deterministic diversified greedy cover set.
     * @param[in] candidates Current executable viewpoints.
     * @param[in] state Measured coverage against which gains are incremental.
     * @param[in] maximum_views Hard bound on the returned set size.
     * @param[in] mandatory_frontier Optional fair-work unit forced into the first
     * view.
     * @param[in] options Gain admission and deterministic diversification policy.
     * @param[in] retained Previously selected views retained while still useful.
     * @return Unordered cover set for subsequent exact Vista matrix ordering.
     *
     * A mandatory contributor bypasses incremental kind thresholds but must
     * still improve its mandatory unit. Retained views are reconsidered against
     * current measured and already reserved coverage; stale views are not
     * retained.
     *
     * @throws std::invalid_argument If a threshold or ratio is invalid.
     */
    std::vector<Viewpoint> Select(
        const std::vector<Viewpoint>& candidates, const CoverageState& state,
        std::size_t maximum_views,
        const std::optional<CoverageId>& mandatory_frontier = {},
        LocalCoverageSelectionOptions options = {},
        const std::vector<Viewpoint>& retained = {}) const;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
