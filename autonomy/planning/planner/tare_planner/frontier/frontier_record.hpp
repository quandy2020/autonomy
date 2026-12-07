/* Copyright 2026 The Openbot Authors. */
/**
 * @file frontier_record.hpp
 * @brief Retry and failure history for one frontier.
 */
#pragma once

#include <cstdint>
#include <string>
#include "autonomy/planning/planner/tare_planner/frontier/frontier_disposition.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/coverage_id.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Stable retry metadata for one frontier CoverageId.
 */
struct FrontierRecord {
    // Stable identity of the frontier requirement.
    CoverageId id;

    // Current scheduling state.
    FrontierDisposition disposition = FrontierDisposition::kPending;

    // Time when the frontier first became pending.
    double first_pending = 0;

    // Earliest time at which the next attempt may run.
    double next_retry = 0;

    // Geometry revision of the most recent failure.
    std::uint64_t failure_revision = 0;

    // Number of failed candidate predictions.
    unsigned failed_predictions = 0;

    // Most recent scheduling or failure diagnostic.
    std::string reason;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
