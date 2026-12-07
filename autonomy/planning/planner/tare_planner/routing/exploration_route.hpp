/* Copyright 2026 The Openbot Authors. */
/**
 * @file exploration_route.hpp
 * @brief Feasible observation visits with immutable FAR route legs.
 */
#pragma once

#include <optional>
#include <vector>
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Feasible ordered visits and their immutable Vista route evidence.
 */
struct ExplorationRoute {
    // Observation viewpoints in visiting order.
    std::vector<Viewpoint> views;
    /**
     * Route at index i connects the preceding endpoint to views[i].
     */
    std::vector<planning::planner::far_planner::FarRoute> legs;
    /**
     * Optional checked route from the final visit to the requested return
     * pose.
     */
    std::optional<planning::planner::far_planner::FarRoute> return_leg;

    // Sum of checked route-leg lengths in meters.
    double distance = 0;

    // Estimated execution time including sensing and turns.
    double total_time = 0;

    // Whether the optimizer could produce a feasible order.
    bool reachable = true;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
