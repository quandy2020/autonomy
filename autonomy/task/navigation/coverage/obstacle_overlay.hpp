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
 * @file obstacle_overlay.hpp
 * @brief Operator exclusions shared by map planning and execution.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_OBSTACLE_OVERLAY_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_OBSTACLE_OVERLAY_HPP_

#include <optional>

#include "autonomy/task/navigation/coverage/proto/coverage.pb.h"

namespace autonomy::task::coverage {

/**
 * @brief Rasterizes request rings after the work perimeter at cell centers.
 * @param[in] request Source grid and world-frame polygons.
 * @return Updated grid or std::nullopt when the original grid can be used.
 * @throws RequestException For incomplete grids, non-finite coordinates or
 * rotation when rasterizing exclusions on a nonempty grid.
 */
std::optional<proto::OccupancyMap> BuildObstacleOverlay(
    const proto::CoverageRequest& request);

/**
 * @brief Returns an independent copy of @p map with exclusions from @p goal.
 * @see BuildObstacleOverlay for callers that can borrow the original grid.
 */
proto::OccupancyMap ApplyObstaclePolygons(const proto::OccupancyMap& map,
                                          const proto::CoverageRequest& goal);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_OBSTACLE_OVERLAY_HPP_
