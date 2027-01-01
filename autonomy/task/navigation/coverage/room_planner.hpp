/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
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
 * @file room_planner.hpp
 * @brief Single-room sweeps and supplemental gap recovery.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_ROOM_PLANNER_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_ROOM_PLANNER_HPP_

#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

class MapConnector;

/**
 * @brief Coverage generated for a single room.
 */
struct RoomCoverage {
  F2CPath path;
  F2CSwaths swaths;
  int arc_turns{0};
  int pivot_turns{0};
  int link_turns{0};
  std::string perimeter_warning;
};

/**
 * @brief Plans perimeter and interior passes for one room.
 * @return Ordered work and turn counts, or an empty path for a degenerate room.
 */
RoomCoverage PlanRoom(const F2CCells& cells, const Configuration& config,
                      const proto::CoverageRequest& goal, bool headland,
                      double tool_width);

/**
 * @brief Build an optional recovery suffix without modifying the primary route.
 * @param[in] primary Validated work path and ordered strips for this room.
 * @param[in] uncovered Residual target polygons after the primary pass.
 * @param[in] centers Room interior inset for the robot footprint.
 * @param[in] connector Inflated occupancy grid used by the primary planner.
 * @param[in] config Motion limits and nominal velocities.
 * @param[in] goal Request specifying the steering model and recovery threshold.
 * @param[in] tool_width Physical implement width, independent of row spacing.
 * @param[in] cancel Cooperative cancellation callback.
 * @return Connected additional strips only. Infeasible patches remain
 * uncovered.
 */
RoomCoverage PlanRoomRecovery(const RoomCoverage& primary,
                              const F2CCells& uncovered,
                              const F2CCells& centers,
                              const MapConnector& connector,
                              const Configuration& config,
                              const proto::CoverageRequest& goal,
                              double tool_width, const CancelChecker& cancel);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_ROOM_PLANNER_HPP_
