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
 * @file geometry.hpp
 * @brief FAR planar geometry, contour sampling, and point averaging.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_GEOMETRY_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_GEOMETRY_HPP_

#include <cmath>
#include <deque>
#include <vector>

#include "autonomy/common/logging.hpp"
#include "autonomy/common/math/math.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/planner/far_planner/common/polygon.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::Geometry
 * @brief FAR planar geometry, contour sampling, and point averaging.
 */
class Geometry {
public:
    Geometry() = delete;

    /**
     * @brief Wrap `index` into [0, size).
     * @param[in] index Input index, may be negative.
     * @param[in] size Modulus; must be positive.
     * @return Index in [0, size).
     */
    static int WrapIndex(int index, int size);

    /**
     * @brief True if the 3D distance is below PlannerContext::Active().kEpsilon.
     * @param[in] left Left-hand point.
     * @param[in] right Right-hand point.
     * @return true when the points coincide.
     */
    static bool IsSamePoint(const Point3D& left, const Point3D& right);

    /**
     * @brief Mean of a non-empty point stack; empty input returns the origin.
     * @tparam PointSequence Sequence of points with CoordinateX/Y/Z.
     * @param[in] points Input points.
     * @return Average xyz.
     */
    template <typename PointSequence>
    static Point3D AveragePoints(const PointSequence& points) {
        Point3D mean(0.f, 0.f, 0.f);
        if (points.empty()) {
            if (PlannerContext::Active().is_debug) {
                AWARN << "Geometry: averaging an empty point stack.";
            }
            return mean;
        }
        for (const auto& point : points) {
            mean = mean + Point3D(Point3D::CoordinateX(point), Point3D::CoordinateY(point),
                                  Point3D::CoordinateZ(point));
        }
        return mean / static_cast<float>(points.size());
    }

    /**
     * @brief Convert Point3D vertices to Vec2d and call Polygon2d::IsPointIn.
     * Degenerate polygons fall back to LineSegment2d::IsPointIn on each edge.
     * @param[in] polygon Contour vertices.
     * @param[in] point Query point.
     * @return true when `point` lies inside or on the boundary.
     */
    static bool PointInsidePolygon(const std::vector<Point3D>& polygon, const Point3D& point);

    /**
     * @brief Convert OpenCV vertices to Vec2d and call Polygon2d::IsPointIn.
     * Degenerate polygons fall back to LineSegment2d::IsPointIn on each edge.
     * @param[in] polygon Contour vertices.
     * @param[in] point Query point.
     * @return true when `point` lies inside or on the boundary.
     */
    static bool PointInsidePolygon(const std::vector<cv::Point2f>& polygon, const cv::Point2f& point);

    /**
     * @brief Convert the segment to LineSegment2d and call DistanceTo.
     * @param[in] point Query point.
     * @param[in] line Segment endpoints.
     * @return Planar distance to the segment.
     */
    static float DistanceToPlanarLineSegment(const Point3D& point, const std::pair<Point3D, Point3D>& line);

    /**
     * @brief Convert the line to LineSegment2d and call GetPerpendicularFoot.
     * @param[in] start Segment start.
     * @param[in] end Segment end.
     * @param[in] point Query point.
     * @return Perpendicular distance to the infinite line.
     */
    static float VerticalDistanceToPlanarLine(const Point3D& start,
                                      const Point3D& end,
                                      const Point3D& point);

    /**
     * @brief True if `point` lies in the cylinder around the segment.
     * The 2D branch calls LineSegment2d::DistanceTo.
     * @param[in] start Cylinder axis start.
     * @param[in] end Cylinder axis end.
     * @param[in] point Query point.
     * @param[in] radius Cylinder radius.
     * @param[in] is_planar True to ignore z.
     * @return true when `point` is inside the cylinder.
     */
    static bool IsInCylinder(const Point3D& start,
                             const Point3D& end,
                             const Point3D& point,
                             float radius,
                             bool is_planar = false);

    /**
     * @brief True if `point` is a convex vertex of `polygon`.
     * Convex means the offset sample lies on the opposite side of the robot.
     * @tparam Point Type with CoordinateX/Y.
     * @param[in] polygon Parent contour.
     * @param[in] point Query vertex.
     * @return true when the vertex is convex.
     */
    template <typename Point>
    static bool IsConvexPoint(const Polygon::SharedPtr& polygon, const Point& point) {
        return Geometry::PointInsidePolygon(polygon->vertices,
                                Point3D(Point3D::CoordinateX(point), Point3D::CoordinateY(point), 0.f)) !=
               polygon->is_robot_inside;
    }

    /**
     * @brief Clockwise angular order around the origin; farther points win ties.
     * @param[in] left Left-hand point.
     * @param[in] right Right-hand point.
     * @return true when left precedes right clockwise.
     */
    static bool ClockwiseLess(const Point3D& left, const Point3D& right);

    /**
     * @brief Order `edge` endpoints clockwise around `center`.
     * @param[in] center Reference origin.
     * @param[in,out] edge Segment whose endpoints are reordered.
     */
    static void ClockwiseTwoPoints(const Point3D& center, std::pair<Point3D, Point3D>& edge);

    /**
     * @brief Sort contour edges clockwise around `center`.
     * @param[in] center Reference origin.
     * @param[in,out] edges Edges to sort and orient.
     */
    static void SortEdgesClockwise(const Point3D& center, std::vector<std::pair<Point3D, Point3D>>& edges);

    /**
     * @brief Surface direction from a contour vertex toward free space.
     * @param[in] end Vertex.
     * @param[in] start Neighbor used to form the local tangent.
     * @param[in] center Vertex position.
     * @param[in] radius Clearance radius, typically PlannerContext::Active().navigation_clearance_distance.
     * @return Unit planar surface direction.
     */
    static Point3D ContourSurfaceDirections(const Point3D& end,
                                   const Point3D& start,
                                   const Point3D& center,
                                   float radius);

    /**
     * @brief Overlap ratio of two contour segments after heading alignment.
     * @param[in] first_line First segment.
     * @param[in] second_line Second segment.
     * @return Match ratio in [0, 1].
     */
    static float LineMatchPercentage(const std::pair<Point3D, Point3D>& first_line, const std::pair<Point3D, Point3D>& second_line);

    /**
     * @brief Sample a square lattice around `center`; intensity stores radial distance.
     * @param[in] center Lattice origin.
     * @param[in] radius Sample radius.
     * @param[in] resolution Lattice spacing.
     * @param[out] points Output samples.
     * @param[in] sort_by_intensity If true, sort samples by increasing radius.
     */
    static void CreatePointsAroundCenter(const Point3D& center,
                                         float radius,
                                         float resolution,
                                         std::vector<Point3D>& points,
                                         bool sort_by_intensity = true);

    /**
     * @brief Consensus position: the sample with the most neighbors inside `margin`.
     * @param[in] positions History of candidate positions.
     * @param[in] margin Inlier radius.
     * @param[out] inlier_size Winning inlier count.
     * @return Mean of the winning inlier set.
     */
    static Point3D RansacPosition(const std::deque<Point3D>& positions,
                                  float margin,
                                  std::size_t& inlier_size);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_GEOMETRY_HPP_
