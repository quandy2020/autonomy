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
 * @file contour_node.hpp
 * @brief Contour vertex used by the FAR visibility graph.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CONTOUR_NODE_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CONTOUR_NODE_HPP_

#include <memory>
#include <utility>
#include <vector>

#include "autonomy/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/common/polygon.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Local free-space topology of a contour or navigation node.
 */
enum NodeFreeDirection {
    UNKNOWN = 0,   ///< Convexity has not been classified yet.
    CONVEX = 1,   ///< Free space opens away from the polygon interior.
    CONCAVE = 2,  ///< Free space opens toward the polygon interior.
    PILLAR = 3    ///< Isolated obstacle with no usable surface pair.
};

/**
 * @class autonomy::planning::planner::far_planner::ContourNode
 * @brief Contour vertex linked along a polygon and matched to NavigationNode.
 *
 * `front` / `back` follow the contour order. `connected_nodes` stores extra
 * contour-graph edges that are not immediate neighbors.
 */
class ContourNode {
public:
    /**
     * Define ContourNode::SharedPtr type
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(ContourNode)

    ContourNode();

    Point3D position;                 ///< Vertex position in the world frame.
    bool is_global_match;             ///< True after a global contour match.
    bool is_contour_necessary;        ///< True if the vertex is required by the contour.
    bool is_ground_associated;         ///< True if terrain height was associated.
    std::size_t navigation_node_id;          ///< Matched navigation node id, or 0.
    NodeFreeDirection free_direction;       ///< Convex / concave / pillar classification.

    std::pair<Point3D, Point3D> surface_directions;  ///< Two surface directions at this vertex.
    Polygon::SharedPtr polygon;      ///< Parent contour polygon.
    ContourNode::SharedPtr front;          ///< Next vertex along the contour.
    ContourNode::SharedPtr back;           ///< Previous vertex along the contour.

    std::vector<ContourNode::SharedPtr> connected_nodes;  ///< Extra contour-graph neighbors.
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_CONTOUR_NODE_HPP_
