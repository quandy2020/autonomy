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
 * @file map_planner.hpp
 * @brief Room ordering, recovery validation and inter-room transfers.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_MAP_PLANNER_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_MAP_PLANNER_HPP_

#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

/**
 * @brief Plan every room of an occupancy map and concatenate one global path.
 *
 * Each room is planned independently so that turn connections never have to
 * cross a wall, then the room paths are joined in nearest-neighbour/2-opt
 * order. The result carries per-room polygons, paths and coverage plus the
 * stitched global path consumed by the visualizer.
 */
ComputeAction::Result PlanMapRegions(
    const Configuration& config, double tool_width,
    const proto::CoverageRequest& goal, const F2CField& master,
    const F2CCells& field, const std::string& frame,
    const CancelChecker& cancel, const Progress& stage);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_MAP_PLANNER_HPP_
