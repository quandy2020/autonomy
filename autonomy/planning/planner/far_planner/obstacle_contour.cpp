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

/** @file obstacle_contour.cpp
 * @brief FAR-style navigation vertices on footprint-offset contour polygons.
 * @details FAR creates one CTNode per contour polygon vertex. Vista keeps the
 *          same topology but offsets each vertex by the robot footprint so the
 *          native route model stays collision-free without a separate
 *          reprojection step.
 */
#include "autonomy/planning/planner/far_planner/obstacle_contour.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Numerical guard for normalized directions.
 */
constexpr double kEpsilon = 1e-9;
/**
 * @brief Maximum miter extension relative to the requested offset.
 */
constexpr double kMiterLimit = 2.0;

/**
 * @brief Quantized world key used to de-duplicate offset vertices.
 */
using VertexKey = std::pair<long long, long long>;

VertexKey VertexKeyOf(const Pose2d& pose) {
    return {static_cast<long long>(std::llround(pose.x * 1e6)),
            static_cast<long long>(std::llround(pose.y * 1e6))};
}

/**
 * @brief True when one polygon bounds intersects any dirty region.
 */
bool IntersectsRegions(const Bounds2d& bounds, const std::vector<Bounds2d>& regions) {
    if (regions.empty()) return true;
    return std::any_of(regions.begin(), regions.end(),
                       [&](const Bounds2d& region) { return bounds.Intersects(region); });
}

/**
 * @brief Offset a counter-clockwise boundary outward by one footprint.
 * @details Each vertex moves along the angle bisector of its outward edge
 *          normals, with the miter length clamped so a sharp corner cannot
 *          shoot across the map.
 */
std::vector<Pose2d> OffsetPolygon(const std::vector<Pose2d>& vertices, double distance,
                                 bool hole) {
    if (vertices.size() < 3 || distance <= 0.0) return vertices;

    /*
     * A hole cycle encloses free space, so its free side is the polygon interior.
     */
    const double signed_distance = hole ? -distance : distance;
    const std::size_t count = vertices.size();
    std::vector<Pose2d> result(count);
    for (std::size_t i = 0; i < count; ++i) {
        const Pose2d& previous = vertices[(i + count - 1) % count];
        const Pose2d& current = vertices[i];
        const Pose2d& next = vertices[(i + 1) % count];
        const double in_x = current.x - previous.x;
        const double in_y = current.y - previous.y;
        const double out_x = next.x - current.x;
        const double out_y = next.y - current.y;
        const double in_length = std::hypot(in_x, in_y);
        const double out_length = std::hypot(out_x, out_y);
        if (in_length <= kEpsilon || out_length <= kEpsilon) {
            result[i] = current;
            continue;
        }

        /*
         * Counter-clockwise boundary: the obstacle lies to the left, so the
         * right-hand normal (dy, -dx) points into free space.
         */
        const double first_x = in_y / in_length;
        const double first_y = -in_x / in_length;
        const double second_x = out_y / out_length;
        const double second_y = -out_x / out_length;
        double bisector_x = first_x + second_x;
        double bisector_y = first_y + second_y;
        double bisector_length = std::hypot(bisector_x, bisector_y);
        if (bisector_length <= kEpsilon) {
            bisector_x = first_x;
            bisector_y = first_y;
            bisector_length = 1.0;
        }
        bisector_x /= bisector_length;
        bisector_y /= bisector_length;
        const double cosine = bisector_x * first_x + bisector_y * first_y;
        double extension = signed_distance / std::max(0.3, cosine);
        extension = std::clamp(extension, -distance * kMiterLimit, distance * kMiterLimit);
        result[i] = {current.x + bisector_x * extension,
                     current.y + bisector_y * extension, 0.0};
    }
    return result;
}

}  // namespace

std::vector<ContourVertex> ObstacleContour::Extract(
    const perception::MapReadView& view, const std::vector<Bounds2d>& regions,
    const EdgeValidator& validator, const std::vector<ContourPolygon>& polygons,
    double offset_distance, bool include_frontier, int frontier_stride) const {
    std::vector<ContourVertex> result;
    if (!view.grid) return result;
    const auto& map = *view.grid;

    /*
     * The lattice resolves clearance in whole cells, so the contour offset
     * carries two extra cells of slack. Without it a chord exactly on the
     * footprint boundary fails the discrete clearance check on one side.
     */
    const double offset = offset_distance >= 0.0
                              ? offset_distance
                              : validator.safety().options().robot_radius +
                                    validator.safety().options().horizontal_margin +
                                    2.0 * map.resolution();
    const double max_x = map.origin_x() + map.width() * map.resolution();
    const double max_y = map.origin_y() + map.height() * map.resolution();
    std::set<VertexKey> seen;
    for (const auto& polygon : polygons) {
        if (polygon.vertices.size() < 3) continue;
        if (!IntersectsRegions(polygon.bounds, regions)) continue;
        const std::vector<Pose2d> shifted_vertices =
            offset <= 0.0 ? polygon.vertices
                          : OffsetPolygon(polygon.vertices, offset, polygon.hole);
        for (Pose2d shifted : shifted_vertices) {
            /*
             * A boundary obstacle has corners outside the rolling window. Pull
             * them onto the last in-map cell instead of dropping the vertex,
             * which is how FAR keeps its boundary contour usable.
             */
            const double inset = map.resolution() * 0.5;
            shifted.x = std::clamp(shifted.x, map.origin_x() + inset,
                                   max_x - inset);
            shifted.y = std::clamp(shifted.y, map.origin_y() + inset,
                                   max_y - inset);
            if (!map.WorldToCell(shifted)) continue;
            if (!seen.insert(VertexKeyOf(shifted)).second) continue;
            if (offset > 0.0 && !validator.PoseSafe(shifted)) {
                /*
                 * FAR boundary vertices sit on the measured edge; allow a free
                 * cell whose footprint only touches unmapped space when the
                 * route model is explicitly allowed to cross unknown cells.
                 */
                const auto cell = map.WorldToCell(shifted);
                if (!cell || map.At(cell->x, cell->y).state !=
                                 autonomy::navigation::CellState::kFree ||
                    !validator.safety().options().allow_unknown) {
                    continue;
                }
            }
            if (offset <= 0.0 && !map.WorldToCell(shifted)) continue;
            ContourVertex vertex;
            vertex.pose = shifted;
            vertex.contour_id = polygon.id;
            vertex.pillar = polygon.pillar;
            result.push_back(vertex);
        }
    }
    if (!include_frontier) return result;

    /*
     * Frontier cells stay free-space vertices: they mark the measured edge and
     * seed exploration without pretending to be part of an obstacle contour.
     */
    for (const auto& region : regions) {
        if (!std::isfinite(region.min_x) || !std::isfinite(region.min_y) ||
            !std::isfinite(region.max_x) || !std::isfinite(region.max_y) ||
            region.min_x > region.max_x || region.min_y > region.max_y) {
            throw std::invalid_argument("invalid contour update bounds");
        }
        if (region.max_x < map.origin_x() || region.max_y < map.origin_y() ||
            region.min_x >= max_x || region.min_y >= max_y) {
            continue;
        }
        const int x0 = std::clamp(static_cast<int>(
            std::floor((region.min_x - map.origin_x()) / map.resolution())), 0, map.width() - 1);
        const int y0 = std::clamp(static_cast<int>(
            std::floor((region.min_y - map.origin_y()) / map.resolution())), 0, map.height() - 1);
        const int x1 = std::clamp(static_cast<int>(
            std::floor((region.max_x - map.origin_x()) / map.resolution())), 0, map.width() - 1);
        const int y1 = std::clamp(static_cast<int>(
            std::floor((region.max_y - map.origin_y()) / map.resolution())), 0, map.height() - 1);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                if (map.At(x, y).state != autonomy::navigation::CellState::kFree) continue;
                bool frontier = false;
                for (int dy = -1; dy <= 1 && !frontier; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        const int nx = x + dx;
                        const int ny = y + dy;
                        if (!map.Contains(nx, ny)) continue;
                        if (map.At(nx, ny).state == autonomy::navigation::CellState::kUnknown) {
                            frontier = true;
                            break;
                        }
                    }
                }
                if (!frontier) continue;
                if (frontier_stride > 1 && (x + y) % frontier_stride != 0) continue;
                Pose2d pose = map.CellCenter(x, y);
                if (!seen.insert(VertexKeyOf(pose)).second) continue;
                if (!validator.PoseSafe(pose) &&
                    !validator.safety().options().allow_unknown) {
                    continue;
                }
                ContourVertex vertex;
                vertex.pose = pose;
                vertex.frontier = true;
                result.push_back(vertex);
            }
        }
    }
    return result;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
