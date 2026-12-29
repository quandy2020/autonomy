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
 * @file polygon.cpp
 * @brief Contour polygon and convex-hull helpers (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/polygon.hpp"

#include <cmath>

#include "autonomy/common/math/math_utils.hpp"
#include "autonomy/common/math/polygon2d.hpp"
#include "autonomy/common/math/vec2d.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

Polygon::Polygon() = default;

std::vector<autonomy::navigation::Pose2d> Polygon::ConvexHull(const std::vector<autonomy::navigation::Pose2d>& vertices) {
    if (vertices.size() < 3) {
        return vertices;
    }

    std::vector<autonomy::common::math::Vec2d> points;
    points.reserve(vertices.size());
    for (const auto& vertex : vertices) {
        points.emplace_back(vertex.x, vertex.y);
    }

    double twice_area = 0.0;
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        twice_area += autonomy::common::math::CrossProd(points[0], points[i], points[i + 1]);
    }
    if (std::abs(twice_area) * 0.5 <= autonomy::common::math::kMathEpsilon) {
        return {};
    }

    autonomy::common::math::Polygon2d hull;
    if (!autonomy::common::math::Polygon2d::ComputeConvexHull(points, &hull)) {
        return {};
    }

    std::vector<autonomy::navigation::Pose2d> hull_vertices;
    hull_vertices.reserve(static_cast<std::size_t>(hull.num_points()));
    for (const auto& point : hull.points()) {
        hull_vertices.push_back({point.x(), point.y(), 0.0});
    }
    return hull_vertices;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
