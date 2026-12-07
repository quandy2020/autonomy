/* Copyright 2026 The Openbot Authors. */
/**
 * @file visit_order_optimizer.hpp
 * @brief Orders observation visits using only planner-owned Vista routes.
 */
#pragma once

#include "autonomy/planning/planner/tare_planner/routing/path_provider.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint.hpp"

#include "autonomy/planning/planner/tare_planner/routing/visit_order_options.hpp"
#include "autonomy/planning/planner/tare_planner/routing/exploration_route.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Builds a feasible visit prefix without inventing route costs.
 */
class VisitOrderOptimizer
{
public:
    /**
     * @brief Order reachable viewpoints using directed Vista route costs.
     * @param[in] start Measured route origin.
     * @param[in] viewpoints Candidate observation endpoints.
     * @param[in] paths Sole owner of route paths, costs, and provenance.
     * @param[in] nominal_speed Positive translational speed in meters per second.
     * @param[in] angular_speed Positive yaw speed in radians per second.
     * @param[in] return_pose Optional required checked endpoint after the last
     * visit.
     * @param[in] keep_first Prefer the first candidate only when its directed legs
     * are feasible.
     * @param[in] cancel_checker Optional cooperative cancellation predicate.
     * @param[in] options Bounded node and directed-order improvement policy.
     * @return A feasible nonempty prefix, or reachable=false when none exists.
     */
    ExplorationRoute Optimize(const Pose2d& start,
                              const std::vector<Viewpoint>& viewpoints,
                              const PathProvider& paths, double nominal_speed,
                              double angular_speed,
                              const std::optional<Pose2d>& return_pose = {},
                              bool keep_first = false,
                              const std::function<bool()>& cancel_checker = {},
                              VisitOrderOptimizerOptions options = {}) const;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
