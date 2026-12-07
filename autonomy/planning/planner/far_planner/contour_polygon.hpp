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
 * @class autonomy::planning::planner::far_planner::ContourPolygonExtractor
 * @file contour_polygon.hpp
 * @brief Closed obstacle polygons extracted from one costmap snapshot.
 */
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "autonomy/planning/planner/far_planner/obstacle_contour.hpp"
#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Closed obstacle polygons extracted from one snapshot.
 */
struct ContourMap {
    // Closed boundaries in the map frame.
    std::vector<ContourPolygon> polygons;
};

/**
 * @brief Trace 4-connected occupied components into simplified closed polygons.
 * @details FAR Planner derives contours from an image; the native port derives
 *          the same ordered boundaries deterministically from the costmap lattice. */
class ContourPolygonExtractor {
public:
    /**
     * @brief Extract polygons and matching contour vertices for the update regions.
     * @param[in] view Immutable map view.
     * @param[in] regions Dirty rectangles in the map frame.
     * @param[in] validator Geometry checks bound to the view.
     * @param[in] robot Optional robot pose for topology filtering.
     * @param[in] simplify_epsilon Simplification tolerance in metres; a negative value uses the default.
     * @param[in] dilation_cells Radius of occupancy dilation in grid cells.
     * @param[in] add_window_boundary True to enable window-aware topology handling when a robot pose is supplied.
     * @return Polygons and contour vertices for the clipped regions.
     */
    ContourMap Extract(const perception::MapReadView& view,
                       const std::vector<Bounds2d>& regions,
                       const EdgeValidator& validator,
                       const std::optional<Pose2d>& robot = std::nullopt,
                       double simplify_epsilon = -1.0,
                       int dilation_cells = 0,
                       bool add_window_boundary = true) const;
};

/**
 * @brief Test whether a point belongs to a closed contour.
 * @param[in] polygon Ordered perimeter vertices.
 * @param[in] point Query pose in the polygon frame.
 * @return True when the point is inside by the even-odd rule.
 */
inline bool PointInPolygon(const std::vector<Pose2d>& polygon, const Pose2d& point) {
    return PolygonGeometry::Contains(polygon, point);
}

/**
 * @brief Test a segment against the closed contour edges.
 * @param[in] from First segment endpoint.
 * @param[in] to Second segment endpoint.
 * @param[in] polygon Ordered perimeter vertices in the same frame.
 * @return True when a contour edge intersects the segment, including collinear overlap.
 */
inline bool SegmentIntersectsPolygon(const Pose2d& from, const Pose2d& to,
                                     const std::vector<Pose2d>& polygon) {
    return PolygonGeometry::SegmentIntersects(from, to, polygon);
}

/**
 * @brief Check a chord against obstacle contours and optionally the occupancy lattice.
 * @param[in] from First chord endpoint.
 * @param[in] to Second chord endpoint.
 * @param[in] polygons Contours keyed by their stable IDs.
 * @param[in] map Occupancy lattice in the contour frame.
 * @param[in] allow_unknown Whether lattice checks permit unknown cells.
 * @param[in] check_lattice Whether to sample the occupancy lattice after polygon checks.
 * @return True when the enabled checks accept the chord.
 */
inline bool SegmentClearOfPolygons(const Pose2d& from, const Pose2d& to,
                                   const std::map<std::uint64_t, ContourPolygon>& polygons,
                                   const autonomy::navigation::GridMap& map,
                                   bool allow_unknown, bool check_lattice = true) {
    return PolygonGeometry::SegmentClear(from, to, polygons, map, allow_unknown,
                                         check_lattice);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
