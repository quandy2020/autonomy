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
 * @file polygon_geometry.cpp
 * @brief Closed-contour predicates used by FAR polygon and visibility checks.
 */
#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

bool PolygonGeometry::Contains(const std::vector<Pose2d>& polygon, const Pose2d& point) {
    if (polygon.size() < 3) return false;
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        const bool crosses = ((a.y > point.y) != (b.y > point.y)) &&
            (point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x);
        if (crosses) inside = !inside;
    }
    return inside;
}

bool PolygonGeometry::SegmentCrosses(const Pose2d& from, const Pose2d& to,
                                     const std::vector<Pose2d>& polygon) {
    if (polygon.size() < 3) return false;
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    constexpr double kTolerance = 1e-6;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1) % polygon.size()];
        const double ex = b.x - a.x;
        const double ey = b.y - a.y;
        const double denominator = dx * ey - dy * ex;
        if (std::abs(denominator) < 1e-12) continue;
        const double qx = a.x - from.x;
        const double qy = a.y - from.y;
        const double t = (qx * ey - qy * ex) / denominator;
        const double u = (qx * dy - qy * dx) / denominator;
        if (t > kTolerance && t < 1.0 - kTolerance &&
            u > kTolerance && u < 1.0 - kTolerance) {
            return true;
        }
    }
    return false;
}

bool PolygonGeometry::SegmentIntersects(const Pose2d& from, const Pose2d& to,
                                        const std::vector<Pose2d>& polygon) {
    if (polygon.size() < 3) return false;
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1) % polygon.size()];
        const double ex = b.x - a.x;
        const double ey = b.y - a.y;
        const double denominator = dx * ey - dy * ex;
        const double qx = a.x - from.x;
        const double qy = a.y - from.y;
        if (std::abs(denominator) < 1e-12) {
            if (std::abs(qx * dy - qy * dx) < 1e-9 && qx * dx + qy * dy >= 0 &&
                qx * dx + qy * dy <= dx * dx + dy * dy) {
                return true;
            }
            continue;
        }
        const double t = (qx * ey - qy * ex) / denominator;
        const double u = (qx * dy - qy * dx) / denominator;
        if (t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9) {
            return true;
        }
    }
    return false;
}

bool PolygonGeometry::VisibleThrough(
    const Pose2d& from, const Pose2d& to,
    const std::map<std::uint64_t, ContourPolygon>& polygons) {
    const Pose2d center{(from.x + to.x) * 0.5, (from.y + to.y) * 0.5, 0.0};
    for (const auto& entry : polygons) {
        const ContourPolygon& polygon = entry.second;
        if (polygon.pillar || polygon.vertices.size() < 3) continue;
        /*
         * The background component wraps the whole map, so its polyline is not
         * a measured obstacle edge. FAR never holds such a contour: its local
         * set only carries obstacles inside sensor range.
         */
        if (polygon.background) continue;
        if (!polygon.hole) {
            if (Contains(polygon.vertices, from) || Contains(polygon.vertices, to)) {
                return false;
            }
            const bool center_inside = Contains(polygon.vertices, center);
            if (polygon.robot_inside != center_inside) return false;
        }
        if (SegmentCrosses(from, to, polygon.vertices)) return false;
    }
    return true;
}

bool PolygonGeometry::SegmentClear(const Pose2d& from, const Pose2d& to,
                                   const std::map<std::uint64_t, ContourPolygon>& polygons,
                                   const autonomy::navigation::GridMap& map,
                                   bool allow_unknown, bool check_lattice) {
    if (!std::isfinite(from.x) || !std::isfinite(from.y) ||
        !std::isfinite(to.x) || !std::isfinite(to.y)) {
        return false;
    }
    for (const auto& entry : polygons) {
        const auto& polygon = entry.second.vertices;
        if (polygon.size() < 3) continue;
        /*
         * A hole contour encloses free space; only its boundary is an obstacle.
         */
        if (!entry.second.hole &&
            (Contains(polygon, from) || Contains(polygon, to))) {
            return false;
        }
        if (SegmentIntersects(from, to, polygon)) return false;
    }
    if (!check_lattice) return true;
    const double distance = std::hypot(to.x - from.x, to.y - from.y);
    const double resolution = map.resolution();
    const int samples = std::max(1, static_cast<int>(std::ceil(distance / resolution)));
    for (int i = 0; i <= samples; ++i) {
        const double ratio = samples == 0 ? 0.0 : static_cast<double>(i) / samples;
        const double x = from.x + (to.x - from.x) * ratio;
        const double y = from.y + (to.y - from.y) * ratio;
        const int cx = static_cast<int>(std::floor((x - map.origin_x()) / resolution));
        const int cy = static_cast<int>(std::floor((y - map.origin_y()) / resolution));
        if (!map.Contains(cx, cy)) return false;
        const auto state = map.At(cx, cy).state;
        if (state == autonomy::navigation::CellState::kOccupied) return false;
        if (state == autonomy::navigation::CellState::kUnknown && !allow_unknown) return false;
    }
    return true;
}

Pose2d PolygonGeometry::Centroid(const std::vector<Pose2d>& vertices) {
    double x = 0.0;
    double y = 0.0;
    for (const auto& vertex : vertices) {
        x += vertex.x;
        y += vertex.y;
    }
    const double count = std::max<std::size_t>(1, vertices.size());
    return {x / count, y / count, 0.0};
}

std::vector<Pose2d> PolygonGeometry::ConvexHull(
    const std::vector<Pose2d>& vertices) {
    std::vector<Pose2d> points = vertices;
    std::sort(points.begin(), points.end(), [](const Pose2d& first,
                                               const Pose2d& second) {
        if (first.x != second.x) return first.x < second.x;
        return first.y < second.y;
    });
    points.erase(std::unique(points.begin(), points.end(),
                             [](const Pose2d& first, const Pose2d& second) {
        return std::abs(first.x - second.x) < 1e-9 &&
               std::abs(first.y - second.y) < 1e-9;
    }), points.end());
    if (points.size() < 3) return points;
    const auto cross = [](const Pose2d& origin, const Pose2d& first,
                          const Pose2d& second) {
        return (first.x - origin.x) * (second.y - origin.y) -
               (first.y - origin.y) * (second.x - origin.x);
    };
    std::vector<Pose2d> lower;
    for (const auto& point : points) {
        while (lower.size() >= 2 &&
               cross(lower[lower.size() - 2], lower.back(), point) <= 0) {
            lower.pop_back();
        }
        lower.push_back(point);
    }
    std::vector<Pose2d> upper;
    for (auto point = points.rbegin(); point != points.rend(); ++point) {
        while (upper.size() >= 2 &&
               cross(upper[upper.size() - 2], upper.back(), *point) <= 0) {
            upper.pop_back();
        }
        upper.push_back(*point);
    }
    lower.pop_back();
    upper.pop_back();
    lower.insert(lower.end(), upper.begin(), upper.end());
    return lower;
}

Bounds2d PolygonGeometry::Bounds(const std::vector<Pose2d>& vertices) {
    if (vertices.empty()) return {0.0, 0.0, 0.0, 0.0};
    Bounds2d bounds{vertices.front().x, vertices.front().y,
                    vertices.front().x, vertices.front().y};
    for (const auto& vertex : vertices) {
        bounds.min_x = std::min(bounds.min_x, vertex.x);
        bounds.min_y = std::min(bounds.min_y, vertex.y);
        bounds.max_x = std::max(bounds.max_x, vertex.x);
        bounds.max_y = std::max(bounds.max_y, vertex.y);
    }
    return bounds;
}

double PolygonGeometry::Perimeter(const std::vector<Pose2d>& vertices) {
    if (vertices.size() < 2) return 0.0;
    double perimeter = 0.0;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Pose2d& a = vertices[i];
        const Pose2d& b = vertices[(i + 1) % vertices.size()];
        perimeter += std::hypot(b.x - a.x, b.y - a.y);
    }
    return perimeter;
}

double PolygonGeometry::DistanceToBoundary(const std::vector<Pose2d>& vertices,
                                           const Pose2d& point) {
    if (vertices.size() < 2) return std::numeric_limits<double>::infinity();
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Pose2d& a = vertices[i];
        const Pose2d& b = vertices[(i + 1) % vertices.size()];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length_squared = dx * dx + dy * dy;
        if (length_squared <= 1e-12) {
            best = std::min(best, std::hypot(point.x - a.x, point.y - a.y));
            continue;
        }
        const double t = std::clamp(
            ((point.x - a.x) * dx + (point.y - a.y) * dy) / length_squared,
            0.0, 1.0);
        best = std::min(best, std::hypot(point.x - (a.x + dx * t),
                                         point.y - (a.y + dy * t)));
    }
    return best;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
