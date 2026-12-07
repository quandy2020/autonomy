/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_lookahead_result.hpp
 * @brief Selected route point and its arc-length progress.
 */
#pragma once

#include "autonomy/planning/planner/tare_planner/routing/route_lookahead_status.hpp"
#include "autonomy/common/navigation/grid_map.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Immutable selection result; it never certifies route execution.
 */
struct RouteLookaheadResult {
    // Selection status and evidence availability.
    RouteLookaheadStatus status = RouteLookaheadStatus::kInvalidRoute;

    // Selected route pose when status indicates success.
    autonomy::navigation::Pose2d pose;

    // Arc length from the exact route start.
    double route_arc_length = 0;

    // True only for the exact requested goal.
    bool final_endpoint = false;

    // Whether clearance shortened the requested lookahead.
    bool line_of_sight_limited = false;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
