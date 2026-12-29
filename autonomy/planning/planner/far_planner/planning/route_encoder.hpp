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
 * @file route_encoder.hpp
 * @brief Encode a FAR node path into the native PlannerServer route.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_ROUTE_ENCODER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_ROUTE_ENCODER_HPP_

#include <string>

#include "autonomy/common/navigation/types.hpp"
#include "autonomy/planning/planner/far_planner/planning/plan_output.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::RouteEncoder
 * @brief Writes a GraphPlanner node path as a native FarRoute polyline.
 *
 * Original FAR publishes only the next waypoint. Native navigation needs the
 * full path, so this adapter sits after GraphPlanner and drops duplicate
 * consecutive poses.
 */
class RouteEncoder {
public:
    /**
     * @brief Encode a planned node path into a native route.
     *
     * The start pose is always the first path point. Consecutive nodes closer
     * than 1e-4 m are skipped. The encoded goal is the live goal vertex when
     * present, otherwise the reprojected free-goal position. Segment yaws
     * follow the planar heading of each edge; the last pose keeps @p goal yaw.
     *
     * @param[in] start Requested start pose.
     * @param[in] goal Requested goal pose, including final orientation.
     * @param[in] plan GraphPlanner output for this query.
     * @param[in] frame_id Coordinate frame written into the path header.
     * @return Native route; success is true when the path has at least two poses.
     */
    static FarRoute Encode(const autonomy::navigation::Pose2d& start,
                           const autonomy::navigation::Pose2d& goal,
                           const PlanOutput& plan, const std::string& frame_id);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_ROUTE_ENCODER_HPP_
