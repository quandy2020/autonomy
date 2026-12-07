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
 * @class autonomy::planning::planner::far_planner::ObstacleContour
 * @file obstacle_contour.hpp
 * @brief Grid contour candidate extraction inside bounded world regions.
 */
#pragma once

#include "autonomy/planning/planner/far_planner/edge_validator.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
/**
 * @brief One extracted contour vertex with FAR-compatible classification.
 */
struct ContourVertex {
    // Candidate vertex in the world grid frame.
    Pose2d pose;

    // Obstacle free direction.
    ContourDirect direct = ContourDirect::kUnknown;

    // Obstacle contour identity (minimum component cell).
    std::uint64_t contour_id = 0;

    // Vertex touches unmapped space.
    bool frontier = false;

    // Vertex lies on the mapped-area boundary.
    bool boundary = false;

    // Small isolated contour, FAR pillar vertex.
    bool pillar = false;
};

/**
 * @brief Generate safe corner, doorway, pillar and frontier poses without mutating source geometry.
 */
class ObstacleContour {
public:
    /**
     * @brief Generate footprint-checked corner, doorway, pillar and frontier vertices.
     * @param[in] map Immutable occupancy view.
     * @param[in] regions Dirty rectangles in the map frame.
     * @param[in] validator Geometry checks for candidate poses.
     * @param[in] polygons Closed contours used to associate candidates.
     * @param[in] offset_distance Explicit offset in metres; a negative value uses the footprint policy.
     * @param[in] include_frontier True to append frontier-cell candidates.
     * @param[in] frontier_stride Frontier sampling interval in grid cells.
     * @return Candidate vertices in the map frame.
     */
    std::vector<ContourVertex> Extract(const perception::MapReadView& map,
                                      const std::vector<Bounds2d>& regions,
                                      const EdgeValidator& validator,
                                      const std::vector<ContourPolygon>& polygons,
                                      double offset_distance = -1.0,
                                      bool include_frontier = true,
                                      int frontier_stride = 1) const;
};
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
