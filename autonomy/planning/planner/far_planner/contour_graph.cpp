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
 * @file contour_graph.cpp
 * @brief FAR contour chains, surface tangents and direction constraints.
 */
#include "autonomy/planning/planner/far_planner/contour_graph.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Local alias of the shared planar constant.
 */
constexpr double kPi = autonomy::navigation::kPi;
/**
 * @brief Numerical guard for normalized directions.
 */
constexpr double kEpsilon = 1e-9;

/**
 * @brief Closest boundary parameter of one point, in normalized arclength.
 */
double BoundaryParameter(const std::vector<Pose2d>& boundary,
                         const std::vector<double>& cumulative, double total,
                         const Pose2d& point) {
    if (boundary.size() < 2 || total <= 1e-12) return 0.0;
    double best = std::numeric_limits<double>::infinity();
    double parameter = 0.0;
    for (std::size_t i = 0; i < boundary.size(); ++i) {
        const Pose2d& a = boundary[i];
        const Pose2d& b = boundary[(i + 1) % boundary.size()];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length = std::hypot(dx, dy);
        if (length <= 1e-12) continue;
        const double t = std::clamp(
            ((point.x - a.x) * dx + (point.y - a.y) * dy) / (length * length), 0.0, 1.0);
        const double px = a.x + dx * t;
        const double py = a.y + dy * t;
        const double distance = std::hypot(point.x - px, point.y - py);
        if (distance < best) {
            best = distance;
            parameter = (cumulative[i] + t * length) / total;
        }
    }
    return parameter;
}

/**
 * @brief Normalize a direction; zero-length directions are invalid.
 */
bool Unit(double dx, double dy, double* ux, double* uy) {
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length) || length <= kEpsilon) return false;
    *ux = dx / length;
    *uy = dy / length;
    return true;
}

/**
 * @brief FAR ContourSurfDirs: tangent through a chord offset by one radius.
 * @return False when the three points are degenerate.
 */
bool ContourTangent(const Pose2d& center, const Pose2d& start, const Pose2d& end,
                    double radius, double* ux, double* uy) {
    const double cex = center.x - end.x;
    const double cey = center.y - end.y;
    const double sex = start.x - end.x;
    const double sey = start.y - end.y;
    const double distance = std::hypot(cex, cey);
    const double start_length = std::hypot(sex, sey);
    if (distance <= kEpsilon || start_length <= kEpsilon) return false;
    const double cosine = std::clamp(
        (cex * sex + cey * sey) / (distance * start_length), -1.0, 1.0);
    const double phi = std::acos(cosine);
    const double height = distance * std::sin(phi);
    if (height < kEpsilon || radius <= kEpsilon) {
        return Unit(end.x - center.x, end.y - center.y, ux, uy);
    }
    const double theta = std::asin(std::clamp(height / radius, 0.0, 1.0));
    double dir_x = 0.0;
    double dir_y = 0.0;
    if (!Unit(sex, sey, &dir_x, &dir_y)) return false;
    const double projection = distance * cosine;
    const double vx = end.x + dir_x * projection;
    const double vy = end.y + dir_y * projection;
    const double shift = radius * std::cos(theta);
    return Unit(vx - dir_x * shift - center.x, vy - dir_y * shift - center.y, ux, uy);
}

}  // namespace

std::vector<OrderedContour> ContourGraph::Build(const VisibilityGraph& graph) {
    /*
     * Group vertices once by contour id. FAR owns one CTNode stack per
     * polygon; scanning every graph node for every polygon made contour
     * rebuilding O(polygons * nodes) on each map update.
     */
    std::unordered_map<std::uint64_t, std::vector<std::pair<NodeId, Pose2d>>>
        nodes_by_contour;
    nodes_by_contour.reserve(graph.polygons.size());
    for (const auto& node_entry : graph.nodes) {
        const VisibilityNode& node = node_entry.second;
        if (!node.contour_id) continue;
        nodes_by_contour[node.contour_id].push_back(
            {node_entry.first, node.pose});
    }
    std::vector<OrderedContour> contours;
    contours.reserve(graph.polygons.size());
    for (const auto& entry : graph.polygons) {
        const ContourPolygon& polygon = entry.second;
        if (polygon.vertices.size() < 2) continue;
        const auto grouped = nodes_by_contour.find(polygon.id);
        if (grouped == nodes_by_contour.end() || grouped->second.empty()) continue;
        std::vector<double> cumulative(polygon.vertices.size(), 0.0);
        double total = 0.0;
        for (std::size_t i = 0; i < polygon.vertices.size(); ++i) {
            cumulative[i] = total;
            const Pose2d& a = polygon.vertices[i];
            const Pose2d& b = polygon.vertices[(i + 1) % polygon.vertices.size()];
            total += std::hypot(b.x - a.x, b.y - a.y);
        }
        if (!std::isfinite(total) || total <= 1e-12) continue;
        std::vector<std::pair<double, NodeId>> ordered;
        ordered.reserve(grouped->second.size());
        for (const auto& [id, pose] : grouped->second) {
            ordered.push_back(
                {BoundaryParameter(polygon.vertices, cumulative, total, pose), id});
        }
        if (ordered.empty()) continue;
        std::sort(ordered.begin(), ordered.end());
        OrderedContour contour;
        contour.id = polygon.id;
        contour.pillar = polygon.pillar;
        contour.robot_inside = polygon.robot_inside;
        contour.polygon = polygon.vertices;
        for (const auto& item : ordered) {
            contour.parameters.push_back(item.first);
            contour.nodes.push_back(item.second);
            contour.positions.push_back(graph.nodes.at(item.second).pose);
            contour.boundary = contour.boundary || graph.nodes.at(item.second).boundary;
        }
        contours.push_back(std::move(contour));
    }
    return contours;
}

SurfaceDirections ContourGraph::SurfaceAt(const OrderedContour& contour,
                                             std::size_t index,
                                             const SurfaceOptions& options) {
    SurfaceDirections directions;
    const std::size_t count = contour.nodes.size();
    if (contour.pillar || count < 3 || index >= count) return directions;
    const Pose2d& center = contour.positions[index];
    auto walk = [&](int step, double* ux, double* uy) {
        std::size_t previous = index;
        std::size_t cursor = index;
        for (std::size_t guard = 0; guard < count; ++guard) {
            const std::size_t next = (cursor + count + step) % count;
            const double distance = autonomy::navigation::Distance(
                contour.positions[next], center);
            if (distance >= options.nav_clear_distance) {
                return ContourTangent(center, contour.positions[previous],
                                      contour.positions[next],
                                      options.nav_clear_distance, ux, uy);
            }
            previous = next;
            cursor = next;
        }
        return false;
    };
    double first_x = 0.0;
    double first_y = 0.0;
    double second_x = 0.0;
    double second_y = 0.0;
    if (!walk(1, &first_x, &first_y) || !walk(-1, &second_x, &second_y)) {
        return directions;
    }
    directions.valid = true;
    directions.first_x = first_x;
    directions.first_y = first_y;
    directions.second_x = second_x;
    directions.second_y = second_y;
    return directions;
}

ContourDirect ContourGraph::ClassifyConvexity(const OrderedContour& contour,
                                                 std::size_t index,
                                                 const SurfaceDirections& directions,
                                                 const SurfaceOptions& options) {
    if (!directions.valid || contour.polygon.size() < 3 || index >= contour.positions.size())
        return ContourDirect::kUnknown;
    const double sum_x = directions.first_x + directions.second_x;
    const double sum_y = directions.first_y + directions.second_y;
    const double length = std::hypot(sum_x, sum_y);

    /*
     * straight wall
     */
    if (length <= kEpsilon) return ContourDirect::kUnknown;
    const Pose2d& position = contour.positions[index];

    /*
     * Native vertices are offset outward by the footprint, unlike FAR CTNodes
     * that sit on the contour. The probe must cross that offset before the
     * leaf length can decide which side of the boundary it lands on.
     */
    const double offset = PolygonGeometry::DistanceToBoundary(contour.polygon, position);
    const double reach = offset + options.leaf_size;
    const Pose2d probe{position.x + sum_x / length * reach,
                       position.y + sum_y / length * reach, 0.0};
    const bool inside = PointInPolygon(contour.polygon, probe);
    return inside != contour.robot_inside ? ContourDirect::kConvex
                                          : ContourDirect::kConcave;
}

double ContourGraph::AngleNoiseForDistance(double distance, double near_distance,
                                              double base_noise) {
    if (!std::isfinite(distance) || distance <= kEpsilon || near_distance <= 0.0) {
        return base_noise;
    }
    const double safe_distance = std::max(distance, near_distance);
    if (distance * std::sin(base_noise) < near_distance) {
        return std::asin(std::clamp(near_distance / safe_distance, 0.0, 1.0));
    }
    return base_noise;
}

bool ContourGraph::AlongContour(double dx, double dy,
                                   const SurfaceDirections& directions,
                                   double noise_cos) {
    if (!directions.valid) return true;
    double ux = 0.0;
    double uy = 0.0;
    if (!Unit(dx, dy, &ux, &uy)) return false;
    const double threshold = std::clamp(noise_cos, -1.0, 1.0);
    return ux * directions.first_x + uy * directions.first_y > threshold ||
           ux * directions.second_x + uy * directions.second_y > threshold;
}

bool ContourGraph::LeavesSurface(double dx, double dy,
                                    const SurfaceDirections& directions,
                                    ContourDirect direct, double noise_cos) {
    if (!directions.valid || direct == ContourDirect::kPillar ||
        direct == ContourDirect::kUnknown) {
        return true;
    }
    double ux = 0.0;
    double uy = 0.0;
    if (!Unit(dx, dy, &ux, &uy)) return false;

    /*
     * FAR IsOutReducedDirs compares each wedge against
     * cos(acos(first . -second) + noise); the two wedges are symmetric.
     */
    const double noise = std::acos(std::clamp(noise_cos, -1.0, 1.0));
    const double opposite =
        -(directions.first_x * directions.second_x +
          directions.first_y * directions.second_y);
    const double threshold =
        std::cos(std::min(kPi, std::acos(std::clamp(opposite, -1.0, 1.0)) + noise));
    const bool first_wedge =
        ux * directions.first_x + uy * directions.first_y > threshold &&
        ux * (-directions.second_x) + uy * (-directions.second_y) > threshold;
    const bool second_wedge =
        ux * directions.second_x + uy * directions.second_y > threshold &&
        ux * (-directions.first_x) + uy * (-directions.first_y) > threshold;
    return first_wedge || second_wedge;
}

bool ContourGraph::Covers(const SurfaceDirections& directions, ContourDirect direct,
                          double dx, double dy, double distance,
                          const SurfaceOptions& options) {
    if (!directions.valid || direct == ContourDirect::kPillar ||
        direct == ContourDirect::kUnknown) {
        return false;
    }
    double ux = 0.0;
    double uy = 0.0;
    if (!Unit(dx, dy, &ux, &uy)) return false;
    const double noise = AngleNoiseForDistance(
        distance, options.near_distance, 2.0 * options.angle_noise);
    const double dot_value = std::cos(std::min(
        kPi, std::acos(std::clamp(
                  directions.first_x * directions.second_x +
                      directions.first_y * directions.second_y,
                  -1.0, 1.0)) + noise));
    if (direct == ContourDirect::kConcave) {
        return ux * directions.first_x + uy * directions.first_y > dot_value &&
               ux * directions.second_x + uy * directions.second_y > dot_value;
    }
    if (direct == ContourDirect::kConvex) {
        return ux * (-directions.second_x) + uy * (-directions.second_y) > dot_value &&
               ux * (-directions.first_x) + uy * (-directions.first_y) > dot_value;
    }
    return false;
}

bool ContourGraph::AdjacentOnContour(const OrderedContour& contour, NodeId a, NodeId b) {
    if (contour.nodes.size() < 2 || contour.pillar) return false;
    const auto first = std::find(contour.nodes.begin(), contour.nodes.end(), a);
    const auto second = std::find(contour.nodes.begin(), contour.nodes.end(), b);
    if (first == contour.nodes.end() || second == contour.nodes.end()) return false;
    const std::size_t count = contour.nodes.size();
    const std::size_t ia = static_cast<std::size_t>(first - contour.nodes.begin());
    const std::size_t ib = static_cast<std::size_t>(second - contour.nodes.begin());
    return (ia + 1) % count == ib || (ib + 1) % count == ia;
}

bool ContourGraph::ChainWithinChord(const OrderedContour& contour, NodeId a, NodeId b,
                                       double chord_radius) {
    if (contour.nodes.size() < 2 || contour.pillar) return false;
    const auto first = std::find(contour.nodes.begin(), contour.nodes.end(), a);
    const auto second = std::find(contour.nodes.begin(), contour.nodes.end(), b);
    if (first == contour.nodes.end() || second == contour.nodes.end()) return false;
    const std::size_t count = contour.nodes.size();
    const std::size_t ia = static_cast<std::size_t>(first - contour.nodes.begin());
    const std::size_t ib = static_cast<std::size_t>(second - contour.nodes.begin());
    if (ia == ib) return false;
    const Pose2d& from = contour.positions[ia];
    const Pose2d& to = contour.positions[ib];
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length = std::hypot(dx, dy);
    if (length <= kEpsilon) return false;
    auto within = [&](std::size_t index) {
        const double vx = contour.positions[index].x - from.x;
        const double vy = contour.positions[index].y - from.y;
        const double projection = (vx * dx + vy * dy) / length;
        if (projection < -chord_radius || projection > length + chord_radius) return false;
        return std::abs(vx * dy - vy * dx) / length <= chord_radius + 1e-9;
    };
    for (int direction : {1, -1}) {
        bool intact = true;
        std::size_t index = ia;
        for (std::size_t step = 0; step + 1 < count; ++step) {
            index = (index + count + direction) % count;
            if (!within(index)) {
                intact = false;
                break;
            }
            if (index == ib) break;
        }
        if (intact && index == ib) return true;
    }
    return false;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
