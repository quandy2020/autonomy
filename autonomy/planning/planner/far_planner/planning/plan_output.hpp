/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file plan_output.hpp
 * @brief GraphPlanner result before native route encoding.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_PLAN_OUTPUT_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_PLAN_OUTPUT_HPP_

#include <vector>

#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/point.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::PlanOutput
 * @brief Node path and goal status produced by one Scheduler::Plan() call.
 *
 * Fields stay public because FarRoutePlanner fills them by assignment before
 * RouteEncoder writes the native FarRoute polyline.
 */
class PlanOutput {
public:
    // Visibility-graph vertices from the robot to the goal, inclusive.
    std::vector<NavigationNode::SharedPtr> path;
    // True when the robot is within the converge distance of the goal.
    bool reach_goal = false;
    // True when the path used free-space parents rather than attemptable parents.
    bool free_nav = false;
    // True when GraphPlanner failed to reconstruct a path to the goal.
    bool planning_fails = false;
    // Goal position after free-space reprojection.
    Point3D free_goal;
    // Live goal vertex, or null after a failed search that reset the goal.
    NavigationNode::SharedPtr goal_node;
    // True when this cycle reused the previously recorded momentum path.
    bool used_momentum = false;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_PLAN_OUTPUT_HPP_
