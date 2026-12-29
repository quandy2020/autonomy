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
 * @file constants.hpp
 * @brief Native plugin defaults that still have to match original FAR yaml.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONSTANTS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONSTANTS_HPP_

#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

// Label bit for a pillar polygon.
inline constexpr std::uint32_t kPolygonPillar = 1u;
// Label bit for a hole polygon.
inline constexpr std::uint32_t kPolygonHole = 2u;
// Label bit when the robot is inside the polygon.
inline constexpr std::uint32_t kPolygonRobotInside = 4u;

// Default goal-adjust radius in meters.
inline constexpr double kDefaultGoalAdjustRadius = 2.0;
// Default momentum reuse limit in planning cycles.
inline constexpr unsigned kDefaultMomentumThreshold = 3;
// Default robot diameter in meters.
inline constexpr double kDefaultRobotDim = 0.8;

inline constexpr char kDefaultTerrainCloudChannel[] = "/terrain_cloud";
inline constexpr char kDefaultScanCloudChannel[] = "/scan_cloud";
inline constexpr char kDefaultLocalTerrainCloudChannel[] = "/terrain_local_cloud";
inline constexpr char kDefaultOdomChannel[] = "/odom";
inline constexpr char kDefaultDecodedGraphChannel[] = "/decoded_vgraph";
inline constexpr char kDefaultRobotVGraphChannel[] = "/robot_vgraph";
inline constexpr char kDefaultResetGraphChannel[] = "/reset_visibility_graph";
inline constexpr char kDefaultUpdateGraphChannel[] = "/update_visibility_graph";
inline constexpr char kDefaultAttemptableChannel[] = "/planning_attemptable";
inline constexpr char kDefaultBoundaryChannel[] = "/navigation_boundary";

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONSTANTS_HPP_
