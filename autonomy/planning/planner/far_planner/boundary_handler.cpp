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
 * @file boundary_handler.cpp
 * @brief Order mapped-window edges into one closed FAR boundary contour.
 */

#include "autonomy/planning/planner/far_planner/boundary_handler.hpp"

#include <algorithm>
#include <cmath>

#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

Pose2d CellPose(const autonomy::navigation::GridMap& map, int x, int y) {
    return map.CellCenter(x, y);
}

void AppendUnique(std::vector<Pose2d>* ring, const Pose2d& pose, double sample_step) {
    if (ring->empty()) {
        ring->push_back(pose);
        return;
    }
    const double gap = autonomy::navigation::Distance(ring->back(), pose);
    if (sample_step > 0.0 && gap < sample_step) {
        return;
    }
    ring->push_back(pose);
}

}  // namespace

std::vector<ContourPolygon> BoundaryHandler::Extract(
    const perception::MapReadView& view, const std::optional<Pose2d>& robot,
    double sample_step) {
    std::vector<ContourPolygon> polygons;
    if (!view.grid || view.grid->width() < 2 || view.grid->height() < 2) {
        return polygons;
    }
    const auto& map = *view.grid;
    const int width = map.width();
    const int height = map.height();
    std::vector<Pose2d> ring;
    ring.reserve(static_cast<std::size_t>(2 * (width + height)));
    for (int x = 0; x < width; ++x) {
        AppendUnique(&ring, CellPose(map, x, 0), sample_step);
    }
    for (int y = 1; y < height; ++y) {
        AppendUnique(&ring, CellPose(map, width - 1, y), sample_step);
    }
    for (int x = width - 2; x >= 0; --x) {
        AppendUnique(&ring, CellPose(map, x, height - 1), sample_step);
    }
    for (int y = height - 2; y > 0; --y) {
        AppendUnique(&ring, CellPose(map, 0, y), sample_step);
    }
    if (ring.size() < 4) {
        return polygons;
    }
    if (autonomy::navigation::Distance(ring.front(), ring.back()) <=
        std::max(sample_step, map.resolution())) {
        ring.pop_back();
    }
    ContourPolygon polygon;

    /*
     * Assigned by GraphUpdater when merging.
     */
    polygon.id = 0;
    polygon.vertices = std::move(ring);
    polygon.bounds = perception::Bounds2d{
        polygon.vertices.front().x, polygon.vertices.front().y,
        polygon.vertices.front().x, polygon.vertices.front().y};
    polygon.perimeter = 0.0;
    for (std::size_t i = 0; i < polygon.vertices.size(); ++i) {
        const Pose2d& a = polygon.vertices[i];
        const Pose2d& b = polygon.vertices[(i + 1) % polygon.vertices.size()];
        polygon.perimeter += autonomy::navigation::Distance(a, b);
        polygon.bounds.min_x = std::min(polygon.bounds.min_x, a.x);
        polygon.bounds.min_y = std::min(polygon.bounds.min_y, a.y);
        polygon.bounds.max_x = std::max(polygon.bounds.max_x, a.x);
        polygon.bounds.max_y = std::max(polygon.bounds.max_y, a.y);
    }
    polygon.pillar = false;
    /*
     * The mapped-window ring encloses the exploration area; only its boundary
     * is an obstacle. Marking it as a hole keeps SegmentClear from rejecting
     * every graph chord whose endpoint lies inside the window.
     */
    polygon.hole = true;
    polygon.robot_inside =
        robot && PolygonGeometry::Contains(polygon.vertices, *robot);
    polygons.push_back(std::move(polygon));
    return polygons;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
