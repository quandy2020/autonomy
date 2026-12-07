/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_lookahead_status.hpp
 * @brief Outcome of selecting a route lookahead point.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Fail-closed route-lookahead outcome.
 */
enum class RouteLookaheadStatus {
    kSelected,
    kInvalidRoute,
    kStaleRoute,
    kMissingEvidence,
    kLineOfSightUnavailable,
    kCanceled,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
