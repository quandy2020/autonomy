/* Copyright 2026 The Openbot Authors. */
/**
 * @file exploration_region.hpp
 * @brief Membership and measured scheduling history of one global region.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>
#include "autonomy/planning/planner/tare_planner/region/exploration_region_status.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/coverage_id.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Same-epoch membership and measured scheduling history for one region.
 */
struct ExplorationRegion {
    // World-lattice region coordinates.
    std::pair<int, int> id;

    // All measured coverage requirements assigned to this region.
    std::vector<CoverageId> member_units;

    // Assigned requirements still below their measured quality target.
    std::vector<CoverageId> pending_units;

    // Sum of area-weighted quality residuals.
    double remaining_area = 0;

    // Robot entries supported by measured poses.
    std::size_t measured_visit_count = 0;

    // Timestamp of the most recent measured robot entry.
    double last_measured_entry = 0;

    // Selected representative used to retain scheduling continuity.
    std::optional<std::uint64_t> last_representative_view_id;

    // Debounced scheduling state.
    ExplorationRegionStatus status =
        ExplorationRegionStatus::kCovered;

    // Empty refreshes since the latest measured pending work.
    std::size_t consecutive_empty_updates =
        0;

    // Scheduling-only admission for a coarse remote move.
    bool remote_relocation_eligible =
        false;

    // Compatible complete passes without an admissible remote view.
    std::size_t consecutive_low_value_passes =
        0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
