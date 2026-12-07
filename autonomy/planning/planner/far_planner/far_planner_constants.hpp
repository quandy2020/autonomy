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
 * @file far_planner_constants.hpp
 * @brief Shared limits and geometry defaults of the FAR route model.
 * @details The plugin, the route planner and the regression fixtures read the
 *          same constants so their defaults cannot drift apart.
 */
#pragma once

#include <cstddef>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Maximum number of retained edge votes.
 */
inline constexpr unsigned kMaximumVoteWindow = 128;
/**
 * @brief Default persistent vertex budget.
 */
inline constexpr std::size_t kDefaultMaximumNodes = 4096;
/**
 * @brief Default nearest-neighbour fanout of one new vertex.
 */
inline constexpr std::size_t kDefaultMaximumConnections = 24;
/**
 * @brief Default maximum chord length of one visibility edge, metres.
 */
inline constexpr double kDefaultMaximumEdgeLength = 30.0;
/**
 * @brief Default identity margin for a contour vertex that moved, metres.
 */
inline constexpr double kDefaultMergeMargin = 0.5;
/**
 * @brief Default consecutive valid observations before an edge is usable.
 */
inline constexpr unsigned kDefaultConfirmationVotes = 1;
/**
 * @brief Default consecutive blocked observations before an edge is removed.
 */
inline constexpr unsigned kDefaultDeletionVotes = 1;
/**
 * @brief Default FAR clear_dumper_thred for a missed contour vertex.
 */
inline constexpr unsigned kDefaultClearVotes = 4;
/**
 * @brief Default FAR vote window size.
 */
inline constexpr unsigned kDefaultVoteWindow = 10;
/**
 * @brief Default FAR near-set radius, metres.
 */
inline constexpr double kDefaultNearDistance = 12.0;
/**
 * @brief Default FAR wide-set radius, metres.
 */
inline constexpr double kDefaultWideDistance = 20.0;
/**
 * @brief Default terrain corridor radius around a candidate edge, metres.
 */
inline constexpr double kDefaultTerrainRadius = 0.6;
/**
 * @brief FAR leaf size used for convexity probes and nav-clear distance.
 */
inline constexpr double kDefaultLeafSize = 0.2;
/**
 * @brief FAR angular noise of the surface direction tests, radians.
 */
inline constexpr double kDefaultAngleNoise = 0.17;
/**
 * @brief FAR-style local fanout used by the parity mode.
 */
inline constexpr std::size_t kFarParityFanout = 16;
/**
 * @brief Extra neighbour pairs reconsidered for one observed vertex.
 */
inline constexpr std::size_t kDefaultReconnectConnections = 8;
/**
 * @brief FAR contour dilation that closes gaps before tracing, metres.
 */
inline constexpr double kFarContourDilationMeters = 1.0;
/**
 * @brief FAR contour simplification: 1.5 * resize_ratio * voxel.
 */
inline constexpr double kFarContourSimplifyFactor = 4.5;
/**
 * @brief Lower bound of the terrain chord sampling step, metres.
 */
inline constexpr double kMinimumChordSampleStep = 0.05;
/**
 * @brief Default free-space goal reprojection radius, metres.
 */
inline constexpr double kDefaultGoalAdjustRadius = 2.0;
/**
 * @brief Default momentum reuse distance, metres.
 */
inline constexpr double kDefaultMomentumDistance = 0.5;
/**
 * @brief Default maximum consecutive momentum reuses.
 */
inline constexpr unsigned kDefaultMomentumThreshold = 5;
/**
 * @brief Local radius for propagating a covered vertex to connected vertices.
 */
inline constexpr double kDefaultCoverageRadius = 2.0;
/**
 * @brief Number of local coverage propagation passes.
 */
inline constexpr unsigned kDefaultCoveragePasses = 2;

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
