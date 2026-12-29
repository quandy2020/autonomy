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
 * @file surface_direction.cpp
 * @brief Contour surface-direction tests used by visibility connections (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/surface_direction.hpp"

#include <algorithm>
#include <cmath>

#include "autonomy/common/math/math.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

const std::pair<Point3D, Point3D> kPillarDirections(Point3D(0.f, 0.f, -1.f), Point3D(0.f, 0.f, -1.f));

}  // namespace

float SurfaceDirection::NoisedCosineValue(float dot_value, bool is_widening, float noise) {
    const float theta = std::acos(autonomy::common::Clamp(dot_value, -1.0f, 1.0f));
    const float signed_noise = is_widening ? noise : -noise;
    const double margin = autonomy::common::Clamp(static_cast<double>(theta + signed_noise),
                                                  0.0, M_PI);
    return static_cast<float>(std::cos(margin));
}

float SurfaceDirection::MarginAngleNoise(float distance, float max_shift, float angle_noise) {
    float margin = angle_noise;
    if (distance * std::sin(margin) < max_shift) {
        margin = std::asin(max_shift / std::max(distance, max_shift));
    }
    return margin;
}

bool SurfaceDirection::IsOutsideReducedDirections(const Point3D& difference, const std::pair<Point3D, Point3D>& surface_directions) {
    const Point3D unit = difference.NormalizePlanar();
    const float noise = SurfaceDirection::MarginAngleNoise(difference.PlanarNorm(), PlannerContext::Active().near_distance, PlannerContext::Active().angle_noise);
    Point3D opposite = -surface_directions.second;
    float threshold = SurfaceDirection::NoisedCosineValue(surface_directions.first * opposite, true, noise);
    if (unit * surface_directions.first > threshold && unit * opposite > threshold) {
        return true;
    }
    opposite = -surface_directions.first;
    threshold = SurfaceDirection::NoisedCosineValue(surface_directions.second * opposite, true, noise);
    return unit * surface_directions.second > threshold && unit * opposite > threshold;
}

bool SurfaceDirection::IsOutsideReducedDirections(const Point3D& difference, const NavigationNode::SharedPtr& node) {
    if (node->free_direction != NodeFreeDirection::PILLAR) {
        return SurfaceDirection::IsOutsideReducedDirections(difference, node->surface_directions);
    }
    return true;
}

bool SurfaceDirection::IsInCoverageDirectionPairs(const Point3D& difference, const NavigationNode::SharedPtr& node) {
    if (node->free_direction == NodeFreeDirection::PILLAR) {
        return false;
    }
    const Point3D unit = difference.NormalizePlanar();
    const std::pair<Point3D, Point3D>& surface_directions = node->surface_directions;
    const float noise =
        SurfaceDirection::MarginAngleNoise(difference.PlanarNorm(), PlannerContext::Active().near_distance, PlannerContext::Active().angle_noise * 2.0f);
    const float threshold = SurfaceDirection::NoisedCosineValue(surface_directions.first * surface_directions.second, true, noise);
    if (node->free_direction == NodeFreeDirection::CONCAVE) {
        return unit * surface_directions.first > threshold && unit * surface_directions.second > threshold;
    }
    if (node->free_direction == NodeFreeDirection::CONVEX) {
        return unit * (-surface_directions.second) > threshold && unit * (-surface_directions.first) > threshold;
    }
    return false;
}

bool SurfaceDirection::IsInContourDirectionPairs(const Point3D& difference, const std::pair<Point3D, Point3D>& surface_directions) {
    const float noise = SurfaceDirection::MarginAngleNoise(difference.PlanarNorm(), PlannerContext::Active().near_distance, PlannerContext::Active().angle_noise);
    const float threshold = std::cos(noise);
    return surface_directions.first.NormalizedDot(difference) > threshold ||
           surface_directions.second.NormalizedDot(difference) > threshold;
}

float SurfaceDirection::DirectionsDistance(const std::pair<Point3D, Point3D>& reference, const std::pair<Point3D, Point3D>& compare) {
    return std::acos(reference.first.NormalizedDot(compare.first)) +
           std::acos(reference.second.NormalizedDot(compare.second));
}

Point3D SurfaceDirection::SurfaceTopologyDirection(const std::pair<Point3D, Point3D>& directions, bool& is_wall) {
    const Point3D topology = directions.first + directions.second;
    is_wall = false;
    if (topology.PlanarNorm() > PlannerContext::Active().kEpsilon) {
        return topology.NormalizePlanar();
    }
    is_wall = true;
    return Point3D();
}

Point3D SurfaceDirection::SurfaceTopologyDirection(const std::pair<Point3D, Point3D>& directions) {
    bool unused_is_wall = false;
    return SurfaceDirection::SurfaceTopologyDirection(directions, unused_is_wall);
}

void SurfaceDirection::CorrectDirectionOrder(const std::pair<Point3D, Point3D>& reference, std::pair<Point3D, Point3D>& directions) {
    if (reference.first * directions.first + reference.second * directions.second <
        reference.first * directions.second + reference.second * directions.first) {
        std::swap(directions.first, directions.second);
    }
}

std::size_t SurfaceDirection::CountPillarDirections(const std::deque<std::pair<Point3D, Point3D>>& direction_stack) {
    std::size_t count = 0;
    for (const auto& directions : direction_stack) {
        if (directions == kPillarDirections) {
            ++count;
        }
    }
    return count;
}

std::pair<Point3D, Point3D> SurfaceDirection::AverageDirections(const std::vector<std::pair<Point3D, Point3D>>& direction_stack) {
    Point3D mean_first;
    Point3D mean_second;
    for (const auto& directions : direction_stack) {
        if (directions == kPillarDirections) {
            continue;
        }
        mean_first = mean_first + directions.first;
        mean_second = mean_second + directions.second;
    }
    return std::pair<Point3D, Point3D>(mean_first.Normalize(), mean_second.Normalize());
}

std::pair<Point3D, Point3D> SurfaceDirection::RansacSurfaceDirections(const std::deque<std::pair<Point3D, Point3D>>& direction_stack,
                                           float margin,
                                           std::size_t& inlier_size) {
    inlier_size = 0;
    std::vector<std::pair<Point3D, Point3D>> inliers;
    const std::size_t pillar_count = SurfaceDirection::CountPillarDirections(direction_stack);
    for (const auto& candidate : direction_stack) {
        if (candidate == kPillarDirections) {
            continue;
        }
        std::vector<std::pair<Point3D, Point3D>> current;
        current.reserve(direction_stack.size());
        for (const auto& other : direction_stack) {
            if (other == kPillarDirections) {
                continue;
            }
            if (SurfaceDirection::DirectionsDistance(candidate, other) < margin) {
                current.push_back(other);
            }
        }
        if (current.size() > inlier_size) {
            inliers.swap(current);
            inlier_size = inliers.size();
        }
    }
    if (pillar_count > inlier_size) {
        inlier_size = pillar_count;
        return kPillarDirections;
    }
    return SurfaceDirection::AverageDirections(inliers);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
