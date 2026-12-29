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
 * @file surface_direction.hpp
 * @brief Contour surface-direction tests used by visibility connections.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_SURFACE_DIRECTION_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_SURFACE_DIRECTION_HPP_

#include <deque>
#include <vector>

#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::SurfaceDirection
 * @brief Contour surface-direction tests used by visibility connections.
 */
class SurfaceDirection {
public:
    SurfaceDirection() = delete;

    /**
     * @brief Cosine of a heading after adding or subtracting angular noise.
     * @param[in] dot_value Cosine of the reference angle.
     * @param[in] is_widening True to widen the cone, false to shrink it.
     * @param[in] noise Angular noise in radians.
     * @return Cosine of the noised heading.
     */
    static float NoisedCosineValue(float dot_value,
                               bool is_widening,
                               float noise = PlannerContext::Active().angle_noise);

    /**
     * @brief Angular noise that keeps the lateral shift within `max_shift`.
     * Near the robot the cone is widened so a small heading error stays inside.
     * @param[in] distance Distance from the robot.
     * @param[in] max_shift Allowed lateral shift.
     * @param[in] angle_noise Base angular noise.
     * @return Effective angular noise.
     */
    static float MarginAngleNoise(float distance, float max_shift, float angle_noise);

    /**
     * @brief True if `difference` leaves the reduced free-space cone of `surface_directions`.
     * @param[in] difference Query direction.
     * @param[in] surface_directions Surface-direction pair.
     * @return true when `difference` is outside the reduced cone.
     */
    static bool IsOutsideReducedDirections(const Point3D& difference, const std::pair<Point3D, Point3D>& surface_directions);

    /**
     * @brief Pillar nodes always pass; otherwise test the node surface pair.
     * @param[in] difference Query direction.
     * @param[in] node Navigation node.
     * @return true when `difference` is outside the reduced cone.
     */
    static bool IsOutsideReducedDirections(const Point3D& difference, const NavigationNode::SharedPtr& node);

    /**
     * @brief True if `difference` lies in the coverage cone of a convex or concave node.
     * @param[in] difference Query direction.
     * @param[in] node Navigation node.
     * @return true when `difference` is covered by the node cone.
     */
    static bool IsInCoverageDirectionPairs(const Point3D& difference, const NavigationNode::SharedPtr& node);

    /**
     * @brief True if `difference` aligns with either contour surface direction.
     * @param[in] difference Query direction.
     * @param[in] surface_directions Contour surface-direction pair.
     * @return true when `difference` matches either direction.
     */
    static bool IsInContourDirectionPairs(const Point3D& difference, const std::pair<Point3D, Point3D>& surface_directions);

    /**
     * @brief Sum of heading errors between two surface-direction pairs.
     * @param[in] reference Reference pair.
     * @param[in] compare Pair to compare.
     * @return Sum of the two heading errors, radians.
     */
    static float DirectionsDistance(const std::pair<Point3D, Point3D>& reference, const std::pair<Point3D, Point3D>& compare);

    /**
     * @brief Unit free-space direction of a surface pair.
     * @param[in] directions Surface-direction pair.
     * @param[out] is_wall Set true when the two directions cancel (a wall vertex).
     * @return Unit topology direction, or the origin for a wall.
     */
    static Point3D SurfaceTopologyDirection(const std::pair<Point3D, Point3D>& directions, bool& is_wall);

    /**
     * @brief Unit free-space direction; wall vertices return the origin.
     * @param[in] directions Surface-direction pair.
     * @return Unit topology direction, or the origin for a wall.
     */
    static Point3D SurfaceTopologyDirection(const std::pair<Point3D, Point3D>& directions);

    /**
     * @brief Swap `directions` if that better matches the order of `reference`.
     * @param[in] reference Reference pair.
     * @param[in,out] directions Pair whose order may be swapped.
     */
    static void CorrectDirectionOrder(const std::pair<Point3D, Point3D>& reference, std::pair<Point3D, Point3D>& directions);

    /**
     * @brief Count pillar sentinels `(0,0,-1)` in a direction history.
     * @param[in] direction_stack Direction history.
     * @return Number of pillar samples.
     */
    static std::size_t CountPillarDirections(const std::deque<std::pair<Point3D, Point3D>>& direction_stack);

    /**
     * @brief Mean of non-pillar surface pairs, each axis renormalized.
     * @param[in] direction_stack Direction samples.
     * @return Averaged surface-direction pair.
     */
    static std::pair<Point3D, Point3D> AverageDirections(const std::vector<std::pair<Point3D, Point3D>>& direction_stack);

    /**
     * @brief Consensus surface pair; returns the pillar sentinel if pillars dominate.
     * @param[in] direction_stack Direction history.
     * @param[in] margin Inlier heading threshold.
     * @param[out] inlier_size Winning inlier count.
     * @return Consensus pair, or the pillar sentinel.
     */
    static std::pair<Point3D, Point3D> RansacSurfaceDirections(const std::deque<std::pair<Point3D, Point3D>>& direction_stack,
                                    float margin,
                                    std::size_t& inlier_size);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_SURFACE_DIRECTION_HPP_
