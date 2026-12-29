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
 * @file geometry.cpp
 * @brief FAR planar geometry, contour sampling, and point averaging (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "autonomy/common/math/line_segment2d.hpp"
#include "autonomy/common/math/math_utils.hpp"
#include "autonomy/common/math/polygon2d.hpp"
#include "autonomy/common/math/vec2d.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

using autonomy::common::math::CrossProd;
using autonomy::common::math::LineSegment2d;
using autonomy::common::math::Polygon2d;
using autonomy::common::math::Vec2d;
using autonomy::common::math::kMathEpsilon;

Vec2d ToVec2d(const Point3D& point) { return Vec2d(point.x(), point.y()); }

Vec2d ToVec2d(const cv::Point2f& point) { return Vec2d(point.x, point.y); }

LineSegment2d ToSegment(const Point3D& start, const Point3D& end) {
    return LineSegment2d(ToVec2d(start), ToVec2d(end));
}

// Convert vertices, then delegate to Polygon2d. Degenerate rings cannot
// construct Polygon2d, so each edge is tested with LineSegment2d::IsPointIn.
template <typename Vertex, typename Convert>
bool PointInsidePolygon(const std::vector<Vertex>& vertices,
                        const Vec2d& point,
                        Convert convert) {
    if (vertices.size() < 3) {
        return false;
    }
    std::vector<Vec2d> points;
    points.reserve(vertices.size());
    for (const auto& vertex : vertices) {
        points.push_back(convert(vertex));
    }
    double twice_area = 0.0;
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        twice_area += CrossProd(points[0], points[i], points[i + 1]);
    }
    if (std::abs(twice_area) <= 2.0 * kMathEpsilon) {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (LineSegment2d(points[i], points[(i + 1) % points.size()]).IsPointIn(point)) {
                return true;
            }
        }
        return false;
    }
    return Polygon2d(std::move(points)).IsPointIn(point);
}

class EdgeClockwiseLess {
public:
    bool operator()(const std::pair<Point3D, Point3D>& left, const std::pair<Point3D, Point3D>& right) const {
        return Geometry::ClockwiseLess((left.first + left.second) / 2.0f,
                             (right.first + right.second) / 2.0f);
    }
};

}  // namespace

int Geometry::WrapIndex(int index, int size) {
    return (size + (index % size)) % size;
}

bool Geometry::IsSamePoint(const Point3D& left, const Point3D& right) {
    return (right - left).SquaredNorm() < PlannerContext::Active().kEpsilon * PlannerContext::Active().kEpsilon;
}

float Geometry::DistanceToPlanarLineSegment(const Point3D& point, const std::pair<Point3D, Point3D>& line) {
    return static_cast<float>(ToSegment(line.first, line.second).DistanceTo(ToVec2d(point)));
}

float Geometry::VerticalDistanceToPlanarLine(const Point3D& start,
                                     const Point3D& end,
                                     const Point3D& point) {
    Vec2d foot;
    return static_cast<float>(ToSegment(start, end).GetPerpendicularFoot(ToVec2d(point), &foot));
}

bool Geometry::IsInCylinder(const Point3D& start,
                            const Point3D& end,
                            const Point3D& point,
                            float radius,
                            bool is_planar) {
    if (is_planar) {
        return ToSegment(start, end).DistanceTo(ToVec2d(point)) <= radius;
    }
    const Point3D axis = end - start;
    const float axis_length = axis.Norm();
    if (axis_length < PlannerContext::Active().kEpsilon) {
        return (point - start).Norm() <= radius;
    }
    const Point3D unit_axis = axis / axis_length;
    const Point3D offset = point - start;
    const float projection = offset * unit_axis;
    if (projection < -radius || projection > axis_length + radius) {
        return false;
    }
    return (offset - unit_axis * projection).Norm() <= radius;
}

bool Geometry::PointInsidePolygon(const std::vector<Point3D>& polygon, const Point3D& point) {
    return PointInsidePolygon(polygon, ToVec2d(point),
                              [](const Point3D& vertex) { return ToVec2d(vertex); });
}

bool Geometry::PointInsidePolygon(const std::vector<cv::Point2f>& polygon, const cv::Point2f& point) {
    return PointInsidePolygon(polygon, ToVec2d(point),
                              [](const cv::Point2f& vertex) { return ToVec2d(vertex); });
}

bool Geometry::ClockwiseLess(const Point3D& left, const Point3D& right) {
    if (left.x() >= 0.0f && right.x() < 0.0f) {
        return true;
    }
    if (left.x() < 0.0f && right.x() >= 0.0f) {
        return false;
    }
    if (left.x() == 0.0f && right.x() == 0.0f) {
        if (left.y() >= 0.0f || right.y() >= 0.0f) {
            return left.y() > right.y();
        }
        return right.y() > left.y();
    }
    const double cross = CrossProd(left.x(), left.y(), right.x(), right.y());
    if (cross < 0.0) {
        return true;
    }
    if (cross > 0.0) {
        return false;
    }
    return ToVec2d(left).LengthSquare() > ToVec2d(right).LengthSquare();
}

void Geometry::ClockwiseTwoPoints(const Point3D& center, std::pair<Point3D, Point3D>& edge) {
    const Point3D centroid = (center + edge.first + edge.second) / 3.0f;
    std::vector<Point3D> vertices = {edge.first - centroid, edge.second - centroid, center - centroid};
    std::sort(vertices.begin(), vertices.end(), Geometry::ClockwiseLess);
    int center_index = 0;
    for (int i = 0; i < 3; ++i) {
        if (Geometry::IsSamePoint(vertices[i], center - centroid)) {
            center_index = i;
            break;
        }
    }
    edge.first = vertices[Geometry::WrapIndex(center_index + 1, 3)] + centroid;
    edge.second = vertices[Geometry::WrapIndex(center_index + 2, 3)] + centroid;
}

void Geometry::SortEdgesClockwise(const Point3D& center, std::vector<std::pair<Point3D, Point3D>>& edges) {
    for (auto& edge : edges) {
        edge.first = edge.first - center;
        edge.second = edge.second - center;
    }
    std::sort(edges.begin(), edges.end(), EdgeClockwiseLess());
    for (auto& edge : edges) {
        edge.first = edge.first + center;
        edge.second = edge.second + center;
        Geometry::ClockwiseTwoPoints(center, edge);
    }
}

Point3D Geometry::ContourSurfaceDirections(const Point3D& end,
                                  const Point3D& start,
                                  const Point3D& center,
                                  float radius) {
    const float distance = (center - end).PlanarNorm();
    const float phi = std::acos((center - end).PlanarNormalizedDot(start - end));
    const float height = distance * std::sin(phi);
    if (height < PlannerContext::Active().kEpsilon) {
        return (end - center).NormalizePlanar();
    }
    const float theta = std::asin(autonomy::common::Clamp(height / radius, -1.0f, 1.0f));
    const Point3D direction = (start - end).NormalizePlanar();
    const Point3D projected = end + direction * distance * std::cos(phi);
    const Point3D contact = projected - direction * radius * std::cos(theta);
    return (contact - center).NormalizePlanar();
}

float Geometry::LineMatchPercentage(const std::pair<Point3D, Point3D>& first_line, const std::pair<Point3D, Point3D>& second_line) {
    const float start_distance = (first_line.first - second_line.first).PlanarNorm();
    const float heading = std::acos((first_line.second - first_line.first).PlanarNormalizedDot(second_line.second - second_line.first));
    if (heading > PlannerContext::Active().accept_alignment || start_distance > PlannerContext::Active().navigation_clearance_distance) {
        return 0.0f;
    }
    const float contour_length = (second_line.second - second_line.first).PlanarNorm();
    float match_length = contour_length;
    if (heading > PlannerContext::Active().kEpsilon) {
        match_length = std::min(match_length, PlannerContext::Active().navigation_clearance_distance / std::tan(heading));
    }
    return match_length / contour_length;
}

void Geometry::CreatePointsAroundCenter(const Point3D& center,
                                        float radius,
                                        float resolution,
                                        std::vector<Point3D>& points,
                                        bool sort_by_intensity) {
    const int half = static_cast<int>(std::ceil(radius / resolution));
    points.clear();
    points.reserve(static_cast<std::size_t>((2 * half + 1) * (2 * half + 1)));
    for (int i = -half; i <= half; ++i) {
        for (int j = -half; j <= half; ++j) {
            Point3D sample(center.x() + resolution * static_cast<float>(i),
                           center.y() + resolution * static_cast<float>(j),
                           center.z());
            sample.set_intensity((sample - center).Norm());
            points.push_back(sample);
        }
    }
    if (sort_by_intensity) {
        std::sort(points.begin(), points.end(), Point3D::IntensityLess());
    }
}

Point3D Geometry::RansacPosition(const std::deque<Point3D>& positions,
                                 float margin,
                                 std::size_t& inlier_size) {
    inlier_size = 0;
    std::vector<Point3D> inliers;
    const float margin_squared = margin * margin;
    for (const auto& candidate : positions) {
        std::vector<Point3D> current;
        current.reserve(positions.size());
        for (const auto& other : positions) {
            if ((candidate - other).SquaredPlanarNorm() < margin_squared) {
                current.push_back(other);
            }
        }
        if (current.size() > inlier_size) {
            inliers.swap(current);
            inlier_size = inliers.size();
        }
    }
    return Geometry::AveragePoints(inliers);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
