/* Copyright 2026 The Openbot Authors. */
/**
 * @file strategy_decision.hpp
 * @brief Local and global route decisions and sampling progress.
 */
#pragma once

#include <optional>
#include "autonomy/planning/planner/tare_planner/routing/exploration_route.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/observation_goal.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Local and global route decisions and sampling progress.
 */
struct StrategyDecision {
    // Ordered visits inside the local planning horizon.
    ExplorationRoute local_route;

    // Ordered relocation visits outside the local horizon.
    ExplorationRoute global_route;

    // Selected observation intent, when an executable candidate exists.
    std::optional<ObservationGoal> goal;

    // Whether planar fallback reachability was checked.
    bool grid_fallback_checked = false;

    // Whether the compatible finite candidate sweep finished.
    bool sweep_checked = false;

    // Whether the candidate work limit was reached.
    bool sampling_limited = false;

    // Whether cancellation interrupted selection.
    bool canceled = false;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
