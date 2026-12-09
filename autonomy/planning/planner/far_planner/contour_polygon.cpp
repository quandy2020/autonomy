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
 * @file contour_polygon.cpp
 * @brief Costmap boundary tracing and polygon-level free-space checks.
 */
#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <cstdio>
#include <set>
#include <stdexcept>
#include <utility>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief FAR util/accept_max_align_angle halved, in radians.
 * @details A vertex is treated as lying on a straight wall when the angle
 *          between its two incident edges is within this tolerance.
 */
constexpr double kWallAcceptAngle = 0.034906585;
using Corner = std::pair<int, int>;
using CornerSet = std::set<Corner>;
using CornerOrder = std::map<Corner, std::vector<Corner>>;

/**
 * @brief Clamp a world coordinate to the map lattice before integer conversion.
 */
int CellCoordinate(double world, double origin, double resolution, int count) {
    const long double cell = std::floor((static_cast<long double>(world) - origin) / resolution);
    if (cell <= 0) return 0;
    if (cell >= count - 1) return count - 1;
    return static_cast<int>(cell);
}

/**
 * @brief 4-connected occupied component labels, keyed by minimum linear cell index.
 */
std::vector<std::uint64_t> LabelComponents(const autonomy::navigation::GridMap& map) {
    const int width = map.width();
    const int height = map.height();
    std::vector<std::uint64_t> labels(static_cast<std::size_t>(width) * height, 0);
    std::vector<int> queue;
    queue.reserve(256);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int start = y * width + x;
            if (labels[start] || map.At(x, y).state != autonomy::navigation::CellState::kOccupied) {
                continue;
            }
            queue.clear();
            queue.push_back(start);
            labels[start] = 1;
            std::uint64_t minimum = static_cast<std::uint64_t>(start);
            for (std::size_t head = 0; head < queue.size(); ++head) {
                const int cell = queue[head];
                const int cx = cell % width;
                const int cy = cell / width;
                const int dx[4] = {1, -1, 0, 0};
                const int dy[4] = {0, 0, 1, -1};
                for (int k = 0; k < 4; ++k) {
                    const int nx = cx + dx[k];
                    const int ny = cy + dy[k];
                    if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
                    const int next = ny * width + nx;
                    if (labels[next] ||
                        map.At(nx, ny).state != autonomy::navigation::CellState::kOccupied) {
                        continue;
                    }
                    labels[next] = 1;
                    queue.push_back(next);
                    minimum = std::min(minimum, static_cast<std::uint64_t>(next));
                }
            }

            /*
             * Component zero is the "unlabelled" sentinel, so shift every id by
             */
        /*
         * one. The padded border component otherwise becomes invisible.
         */
        for (int cell : queue) labels[cell] = minimum + 1;
        }
    }
    return labels;
}

/**
 * @brief Add one oriented cell side to the boundary graph.
 */
void AddSide(CornerOrder* order, const Corner& from, const Corner& to) {
    (*order)[from].push_back(to);
}

/**
 * @brief Build the oriented boundary of one 4-connected obstacle component.
 */
CornerOrder BuildBoundary(const autonomy::navigation::GridMap& map,
                          const std::vector<std::uint64_t>& labels,
                          const std::vector<int>& component_cells,
                          std::uint64_t id) {
    CornerOrder order;
    const int width = map.width();
    const int height = map.height();
    for (const int cell : component_cells) {
        const int y = cell / width;
        const int x = cell % width;
        const Corner bottom_left{x, y};
        const Corner bottom_right{x + 1, y};
        const Corner top_right{x + 1, y + 1};
        const Corner top_left{x, y + 1};
        if (y == 0 ||
            labels[static_cast<std::size_t>(y - 1) * width + x] != id) {
            AddSide(&order, bottom_left, bottom_right);
        }
        if (x + 1 >= width ||
            labels[static_cast<std::size_t>(y) * width + (x + 1)] != id) {
            AddSide(&order, bottom_right, top_right);
        }
        if (y + 1 >= height ||
            labels[static_cast<std::size_t>(y + 1) * width + x] != id) {
            AddSide(&order, top_right, top_left);
        }
        if (x == 0 ||
            labels[static_cast<std::size_t>(y) * width + (x - 1)] != id) {
            AddSide(&order, top_left, bottom_left);
        }
    }
    return order;
}

/**
 * @brief Resample a closed polygon at a uniform arc-length step.
 */
std::vector<Pose2d> ResampleClosed(const std::vector<Pose2d>& polygon, double step) {
    std::vector<Pose2d> result;
    if (polygon.size() < 2 || step <= 1e-9) return polygon;

    /*
     * Anchor the walk at the lexicographically smallest vertex so the sample
     * phase does not rotate when a contour is re-extracted.
     */
    std::size_t anchor = 0;
    for (std::size_t i = 1; i < polygon.size(); ++i) {
        if (polygon[i].x < polygon[anchor].x - 1e-9 ||
            (std::abs(polygon[i].x - polygon[anchor].x) <= 1e-9 &&
             polygon[i].y < polygon[anchor].y)) {
            anchor = i;
        }
    }
    double carry = 0.0;
    for (std::size_t offset = 0; offset < polygon.size(); ++offset) {
        const std::size_t i = (anchor + offset) % polygon.size();
        const Pose2d& a = polygon[i];
        const Pose2d& b = polygon[(i + 1) % polygon.size()];
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        if (length <= 1e-12) continue;
        double position = step - carry;
        while (position <= length) {
            const double ratio = position / length;
            result.push_back({a.x + (b.x - a.x) * ratio, a.y + (b.y - a.y) * ratio, 0.0});
            position += step;
        }
        carry = length - (position - step);
    }
    return result;
}

double PointLineDistance(const Pose2d& p, const Pose2d& a, const Pose2d& b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length <= 1e-12) return std::hypot(p.x - a.x, p.y - a.y);
    return std::abs(dy * p.x - dx * p.y + b.x * a.y - b.y * a.x) / length;
}

/**
 * @brief Ramer-Douglas-Peucker simplification for a closed boundary.
 */
std::vector<Pose2d> Simplify(const std::vector<Pose2d>& points, double epsilon) {
    if (points.size() < 4) return points;
    std::vector<bool> keep(points.size(), false);
    keep.front() = keep.back() = true;
    std::vector<std::pair<std::size_t, std::size_t>> stack{{0, points.size() - 1}};
    while (!stack.empty()) {
        const auto [first, last] = stack.back();
        stack.pop_back();
        double maximum = 0;
        std::size_t index = first;
        for (std::size_t i = first + 1; i < last; ++i) {
            const double distance = PointLineDistance(points[i], points[first], points[last]);
            if (distance > maximum) {
                maximum = distance;
                index = i;
            }
        }
        if (maximum > epsilon && index > first && index < last) {
            keep[index] = true;
            stack.push_back({first, index});
            stack.push_back({index, last});
        }
    }
    std::vector<Pose2d> result;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (keep[i]) result.push_back(points[i]);
    }
    return result;
}

double SignedArea(const std::vector<Pose2d>& polygon) {
    double area = 0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1) % polygon.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return area * 0.5;
}

bool Collinear(const Pose2d& a, const Pose2d& b, const Pose2d& c) {
    return std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) < 1e-9;
}

/**
 * @brief Remove duplicate and collinear vertices from a closed boundary.
 */
std::vector<Pose2d> CleanPolygon(std::vector<Pose2d> polygon) {
    if (polygon.size() > 1 &&
        std::hypot(polygon.front().x - polygon.back().x,
                   polygon.front().y - polygon.back().y) < 1e-9) {
        polygon.pop_back();
    }
    if (polygon.size() < 3) return {};
    bool changed = true;
    while (changed && polygon.size() >= 3) {
        changed = false;
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            const auto& a = polygon[(i + polygon.size() - 1) % polygon.size()];
            const auto& b = polygon[i];
            const auto& c = polygon[(i + 1) % polygon.size()];
            if (Collinear(a, b, c)) {
                polygon.erase(polygon.begin() + static_cast<std::ptrdiff_t>(i));
                changed = true;
                break;
            }
        }
    }
    return polygon.size() >= 3 ? polygon : std::vector<Pose2d>{};
}

/**
 * @brief FAR ContourDetector::RemoveWallConnection on a closed boundary.
 * @details A vertex whose two incident edges are within the acceptance angle
 *          of a straight line carries no routing information. FAR drops it, so
 *          one straight wall yields two corner vertices instead of one vertex
 *          per lattice step. Keeping those wall vertices is what turned the
 *          native graph into a wall-hugging mesh.
 */
std::vector<Pose2d> RemoveWallVertices(const std::vector<Pose2d>& polygon,
                                       double tolerance_radians) {
    if (polygon.size() < 3) return polygon;
    const double limit = std::cos(std::max(1e-6, tolerance_radians));
    auto collinear = [&](const Pose2d& a, const Pose2d& b, const Pose2d& c) {
        const double ax = b.x - a.x;
        const double ay = b.y - a.y;
        const double bx = c.x - b.x;
        const double by = c.y - b.y;
        const double an = std::hypot(ax, ay);
        const double bn = std::hypot(bx, by);
        if (an <= 1e-9 || bn <= 1e-9) return true;
        return std::abs((ax * bx + ay * by) / (an * bn)) >= limit;
    };
    std::vector<Pose2d> result;
    result.reserve(polygon.size());
    for (const auto& point : polygon) {
        while (result.size() >= 2 &&
               collinear(result[result.size() - 2], result.back(), point)) {
            result.pop_back();
        }
        result.push_back(point);
    }
    /*
     * The walk above cannot see the seam between the last and first vertex.
     * Drop the closing vertex while it stays on the line through its
     * neighbours so a wall spanning the seam also collapses.
     */
    while (result.size() >= 3 &&
           collinear(result[result.size() - 2], result.back(), result.front())) {
        result.pop_back();
    }
    return result.size() >= 3 ? result : polygon;
}

}  // namespace

ContourMap ContourPolygonExtractor::Extract(const perception::MapReadView& view,
                                            const std::vector<Bounds2d>& regions,
                                            const EdgeValidator& validator,
                                            const std::optional<Pose2d>& robot,
                                            double simplify_epsilon,
                                            int dilation_cells,
                                            bool add_window_boundary) const {
    ContourMap result;
    if (!view.grid) return result;
    const auto& map = *view.grid;

    /*
     * FAR's contour image inflates points and blurs them, which closes small
     * gaps between wall segments before findContours. Dilate the lattice copy
     * so a partially observed room still forms an enclosing contour.
     */
    std::optional<autonomy::navigation::GridMap> padded;
    const autonomy::navigation::GridMap* base = &map;
    if (robot && add_window_boundary) {
        /*
         * FAR closes wall contours against the image border. Padding the
         * lattice with one occupied ring reproduces that closure so a wall
         * chain reaching the window edge still forms an enclosing contour.
         */
        padded.emplace(map.width() + 2, map.height() + 2, map.resolution(),
                       map.origin_x() - map.resolution(),
                       map.origin_y() - map.resolution(), map.frame_id());
        padded->Fill({autonomy::navigation::CellState::kOccupied, 0.0});
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x) padded->Set(x + 1, y + 1, map.At(x, y));
        }
        base = &*padded;
    }
    std::optional<autonomy::navigation::GridMap> dilated;
    const autonomy::navigation::GridMap* traced = base;
    if (dilation_cells > 0) {
        dilated.emplace(base->width(), base->height(), base->resolution(),
                        base->origin_x(), base->origin_y(), base->frame_id());
        *dilated = *base;
        for (int y = 0; y < base->height(); ++y) {
            for (int x = 0; x < base->width(); ++x) {
                if (base->At(x, y).state != autonomy::navigation::CellState::kOccupied) continue;
                for (int dy = -dilation_cells; dy <= dilation_cells; ++dy) {
                    for (int dx = -dilation_cells; dx <= dilation_cells; ++dx) {
                        const int nx = x + dx;
                        const int ny = y + dy;
                        if (!base->Contains(nx, ny)) continue;
                        dilated->Set(nx, ny, {autonomy::navigation::CellState::kOccupied, 0.0});
                    }
                }
            }
        }
        traced = &*dilated;
    }
    const auto labels = LabelComponents(*traced);
    const double resolution = map.resolution();
    const double epsilon = simplify_epsilon > 0.0 ? simplify_epsilon
                                                   : std::max(1e-6, resolution * 0.25);
    const double pillar_perimeter = 8.0 * (validator.safety().options().robot_radius +
                                            validator.safety().options().horizontal_margin);
    constexpr std::uint64_t kLoopIdStride = 256;
    std::set<std::uint64_t> active;
    std::map<std::uint64_t, std::vector<int>> component_cells;
    std::map<std::uint64_t, int> loop_counts;
    std::map<std::uint64_t, int> hole_counts;
    std::vector<bool> structural_holes;
    const std::uint64_t window_component =
        (robot && add_window_boundary && !labels.empty()) ? labels.front() : 0;

    /*
     * labels follow the traced lattice, which may be padded one cell around
     * the map; using the unpadded width here misaligned every lookup.
     */
    for (int y = 0; y < traced->height(); ++y) {
        for (int x = 0; x < traced->width(); ++x) {
            const auto id = labels[static_cast<std::size_t>(y) * traced->width() + x];
            if (id) {
                active.insert(id);
                component_cells[id].push_back(y * traced->width() + x);
            }
        }
    }
    for (const auto id : active) {
        if (window_component && id == window_component) {
            /*
             * The padded one-cell window ring is an artificial closure. The
             * BoundaryHandler supplies the real mapped-window contour, so
             * keeping this component would duplicate the same boundary.
             */
            continue;
        }
        auto order = BuildBoundary(*traced, labels, component_cells[id], id);
        if (order.empty()) continue;
        int loop_index = 0;

        /*
         * Trace all closed loops of this component. Diagonal contacts can
         * produce more than one loop; each is kept as a separate polygon.
         */
        while (!order.empty()) {
            Corner start = order.begin()->first;
            std::vector<Corner> loop;
            Corner current = start;
            Corner previous = start;
            bool closed = false;
            const std::size_t max_steps = order.size() + 4;
            for (std::size_t guard = 0; guard < max_steps; ++guard) {
                auto it = order.find(current);
                if (it == order.end() || it->second.empty()) break;
                auto& candidates = it->second;
                std::size_t choice = 0;
                if (candidates.size() > 1 && current != start) {
                    const double in_x = current.first - previous.first;
                    const double in_y = current.second - previous.second;
                    double best = -std::numeric_limits<double>::infinity();
                    for (std::size_t i = 0; i < candidates.size(); ++i) {
                        const double out_x = candidates[i].first - current.first;
                        const double out_y = candidates[i].second - current.second;
                        const double cross = in_x * out_y - in_y * out_x;
                        if (cross > best) {
                            best = cross;
                            choice = i;
                        }
                    }
                }
                const Corner next = candidates[choice];
                candidates.erase(candidates.begin() + static_cast<std::ptrdiff_t>(choice));
                if (candidates.empty()) order.erase(it);
                loop.push_back(current);
                previous = current;
                current = next;
                if (current == start) {
                    closed = true;
                    break;
                }
            }
            if (!closed || loop.size() < 3) continue;
            std::vector<Pose2d> world;
            world.reserve(loop.size() + 1);
            for (const auto& corner : loop) {
                // traced may be padded one cell outside the source lattice.
                // Its own origin is the only correct corner-to-world frame.
                world.push_back({traced->origin_x() + corner.first * resolution,
                                 traced->origin_y() + corner.second * resolution, 0.0});
            }
            world.push_back(world.front());
            auto simplified = loop.size() <= 4 ? world : Simplify(world, epsilon);
            auto cleaned = CleanPolygon(std::move(simplified));
            if (cleaned.size() < 3) continue;
            /*
             * FAR ContourDetector::AdjecentDistanceFilter removes the vertices
             * that only describe a straight run of wall. Apply the same
             * acceptance angle here; without it every lattice step becomes a
             * routing vertex.
             */
            cleaned = RemoveWallVertices(cleaned, kWallAcceptAngle);
            const bool hole = SignedArea(cleaned) < 0;
            if (hole) std::reverse(cleaned.begin(), cleaned.end());

            const auto bounds = PolygonGeometry::Bounds(cleaned);
            if (!regions.empty()) {
                bool intersects = false;
                for (const auto& region : regions) {
                    if (bounds.Intersects(region)) {
                        intersects = true;
                        break;
                    }
                }
                if (!intersects) continue;
            }
            ContourPolygon polygon;
            /*
             * One occupied component can trace multiple closed loops (outer
             * boundary, hole, diagonal contact). Keep every loop as a separate
             * contour identity instead of overwriting the previous loop in the
             * id-keyed polygon map.
             */
            polygon.id = id * kLoopIdStride +
                         static_cast<std::uint64_t>(loop_index++);
            polygon.vertices = std::move(cleaned);
            polygon.bounds = bounds;
            polygon.perimeter = PolygonGeometry::Perimeter(polygon.vertices);
            polygon.pillar = polygon.perimeter <= pillar_perimeter;
            polygon.robot_inside = robot && PointInPolygon(polygon.vertices, *robot);
            /*
             * A contour that encloses the robot is a wall/window ring: the
             * robot occupies its free interior, so only the ring boundary is
             * an obstacle. A solid obstacle normally has robot_inside=false
             * and keeps its filled interior.
             */
            polygon.hole = hole || polygon.robot_inside;

            /*
             * FAR ContourDetector::TopoFilterContours keeps only contours that
             * enclose the robot; a free-standing obstacle is left to the local
             * execution layer. Window-boundary contours stay because they carry
             * the mapped edge rather than an obstacle interior.
             */
            const double bounds_epsilon = 1e-9;
            const bool touches_boundary =
                polygon.bounds.min_x <= map.origin_x() + bounds_epsilon ||
                polygon.bounds.min_y <= map.origin_y() + bounds_epsilon ||
                polygon.bounds.max_x >= map.origin_x() +
                    map.width() * map.resolution() - bounds_epsilon ||
                polygon.bounds.max_y >= map.origin_y() +
                    map.height() * map.resolution() - bounds_epsilon;
            polygon.background = touches_boundary;
            if (add_window_boundary && robot && !polygon.robot_inside &&
                !touches_boundary) {
                continue;
            }
            ++loop_counts[id];
            structural_holes.push_back(hole);
            if (hole) ++hole_counts[id];
            result.polygons.push_back(std::move(polygon));
        }
    }
    /*
     * A closed wall/window ring yields an outer loop and an inner free-space
     * hole. Keeping the outer loop would make SegmentClear treat the whole
     * room as a solid obstacle. Retain the hole loop as the navigable wall
     * boundary and drop the outer loop. A single-loop component stays solid.
     */
    if (!result.polygons.empty()) {
        std::vector<ContourPolygon> filtered;
        filtered.reserve(result.polygons.size());
        for (std::size_t index = 0; index < result.polygons.size(); ++index) {
            auto& polygon = result.polygons[index];
            const std::uint64_t component = polygon.id / kLoopIdStride;
            const bool structural_hole = structural_holes[index];
            if (loop_counts[component] > 1 && hole_counts[component] > 0 &&
                !structural_hole) {
                continue;
            }
            if (loop_counts[component] > 1 && hole_counts[component] > 0 &&
                structural_hole) {
                polygon.hole = true;
            }
            filtered.push_back(std::move(polygon));
        }
        result.polygons = std::move(filtered);
    }
    return result;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
