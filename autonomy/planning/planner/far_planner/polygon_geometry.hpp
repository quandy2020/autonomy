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
 * @class autonomy::planning::planner::far_planner::PolygonGeometry
 * @file polygon_geometry.hpp
 * @brief Closed-contour predicates used by FAR polygon and visibility checks.
 */
#pragma once

#include <cstdint>
#include <map>
#include <vector>

#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Planar polygon tests matching FAR's contour-boundary predicates.
 */
class PolygonGeometry {
public:
    PolygonGeometry() = delete;

    /**
     * @brief Test whether a point belongs to a closed contour.
     * @param[in] polygon Ordered perimeter vertices.
     * @param[in] point Query pose in the polygon frame.
     * @return True when the point is inside by the even-odd rule.
     */
    static bool Contains(const std::vector<Pose2d>& polygon, const Pose2d& point);

    /**
     * @brief Test a segment against the closed contour edges.
     * @param[in] from First segment endpoint.
     * @param[in] to Second segment endpoint.
     * @param[in] polygon Ordered perimeter vertices in the same frame.
     * @return True when a contour edge intersects the segment, including collinear overlap.
     */
    static bool SegmentIntersects(const Pose2d& from, const Pose2d& to,
                                  const std::vector<Pose2d>& polygon);

    /**
     * @brief Test a chord for a proper crossing of a closed contour.
     * @details Contour vertices lie on their own polyline, so a chord that ends
     *          at a vertex touches that contour by construction. FAR's
     *          POLYOPS::doIntersect reports no intersection for a shared
     *          endpoint or a collinear overlap, which is what lets a vertex
     *          connect along its own wall. This predicate keeps that behaviour.
     * @param[in] from First chord endpoint.
     * @param[in] to Second chord endpoint.
     * @param[in] polygon Closed contour polyline.
     * @return True only when the chord crosses the polyline transversally.
     */
    static bool SegmentCrosses(const Pose2d& from, const Pose2d& to,
                               const std::vector<Pose2d>& polygon);

    /**
     * @brief Certify a chord against the extracted contour set.
     * @details Port of FAR ContourGraph::IsPointsConnectFreePolygon for the
     *          grid-derived contour model: a solid contour rejects a chord that
     *          ends inside it or whose midpoint lies on the opposite side of the
     *          robot; every contour rejects a chord that crosses its polyline.
     *          Enclosure rings contribute their boundary only.
     * @param[in] from First chord endpoint.
     * @param[in] to Second chord endpoint.
     * @param[in] polygons Contours keyed by their stable IDs.
     * @return True when no contour blocks the chord.
     */
    static bool VisibleThrough(const Pose2d& from, const Pose2d& to,
                               const std::map<std::uint64_t, ContourPolygon>& polygons);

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
    static bool SegmentClear(const Pose2d& from, const Pose2d& to,
                             const std::map<std::uint64_t, ContourPolygon>& polygons,
                             const autonomy::navigation::GridMap& map,
                             bool allow_unknown, bool check_lattice = true);

    /**
     * @brief Compute the planar center of a closed polygon.
     * @param[in] vertices Ordered perimeter vertices.
     * @return Center in the vertex frame.
     */
    static Pose2d Centroid(const std::vector<Pose2d>& vertices);

    /**
     * @brief Compute the planar convex hull of a vertex set.
     * @param[in] vertices Input vertices; duplicate points are ignored.
     * @return Counter-clockwise hull vertices without collinear interior points.
     */
    static std::vector<Pose2d> ConvexHull(const std::vector<Pose2d>& vertices);

    /**
     * @brief Compute the axis-aligned extent of a closed polygon.
     * @param[in] vertices Ordered perimeter vertices.
     * @return World-frame bounds; empty polygons produce an empty box at zero.
     */
    static Bounds2d Bounds(const std::vector<Pose2d>& vertices);

    /**
     * @brief Compute the closed boundary length.
     * @param[in] vertices Ordered perimeter vertices.
     * @return Perimeter in metres.
     */
    static double Perimeter(const std::vector<Pose2d>& vertices);

    /**
     * @brief Distance from a point to the closest polygon edge.
     * @param[in] vertices Ordered perimeter vertices.
     * @param[in] point Query pose.
     * @return Distance in metres; infinity for a degenerate polygon.
     */
    static double DistanceToBoundary(const std::vector<Pose2d>& vertices,
                                     const Pose2d& point);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
