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
 * @file polygon.hpp
 * @brief Contour polygon extracted from the terrain image, and convex-hull helpers.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_POLYGON_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_POLYGON_HPP_

#include <memory>
#include <vector>

#include "autonomy/common/macros.hpp"
#include "autonomy/common/navigation/types.hpp"
#include "autonomy/planning/planner/far_planner/common/point.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::Polygon
 * @brief Closed contour with robot-inside and pillar flags.
 */
class Polygon {
public:
    /**
     * Define Polygon::SharedPtr type
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(Polygon)

    /**
     * @brief Construct an empty contour with default flags.
     */
    Polygon();

    // Contour vertices in order.
    std::vector<Point3D> vertices;
    // True if the robot lies inside the contour.
    bool is_robot_inside = false;
    // True if the contour is an isolated pillar.
    bool is_pillar = false;
    // Contour length.
    float perimeter = 0.f;

    /**
     * @brief Compute the convex hull of planar poses.
     * @param[in] vertices Input contour vertices; z is ignored.
     * @return Hull vertices, the input when fewer than 3 points, or empty if degenerate.
     */
    static std::vector<autonomy::navigation::Pose2d> ConvexHull(
        const std::vector<autonomy::navigation::Pose2d>& vertices);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_POLYGON_HPP_
