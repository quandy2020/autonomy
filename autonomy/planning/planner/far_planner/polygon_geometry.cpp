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

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
