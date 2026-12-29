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
 * @file terrain_ingress_options.hpp
 * @brief Occupancy-to-terrain conversion options.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_INGRESS_OPTIONS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_INGRESS_OPTIONS_HPP_

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::TerrainIngressOptions
 * @brief Flags that control GridMap to FAR terrain-cloud conversion.
 *
 * Fields stay public because FarRoutePlanner fills them by assignment.
 */
class TerrainIngressOptions {
public:
    // True to emit unknown cells as free-space samples.
    bool allow_unknown = false;
    // Obstacle height written into occupied cells.
    float vehicle_height = 0.75f;
    // Occupancy maps have no lidar returns on free space; a closed border
    // supplies the obstacle contour FAR needs to initialize a visibility graph.
    bool occupy_border = true;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_INGRESS_OPTIONS_HPP_
