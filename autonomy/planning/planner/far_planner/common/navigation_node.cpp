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
 * @file navigation_node.cpp
 * @brief Navigation vertex of the FAR visibility graph (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"

#include <algorithm>
#include <functional>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

bool NavigationNode::Equal::operator()(const SharedPtr& left, const SharedPtr& right) const {
    return left->id == right->id;
}

std::size_t NavigationNode::Hash::operator()(const SharedPtr& node) const {
    return std::hash<std::size_t>()(node->id);
}

bool NavigationNode::GraphScoreGreater::operator()(const SharedPtr& left,
                                                   const SharedPtr& right) const {
    return left->graph_score > right->graph_score;
}

bool NavigationNode::EstimatedTotalScoreGreater::operator()(const SharedPtr& left,
                                                            const SharedPtr& right) const {
    return left->estimated_total_score > right->estimated_total_score;
}

bool NavigationNode::IntensityLess::operator()(const SharedPtr& left,
                                               const SharedPtr& right) const {
    return left->position.intensity() < right->position.intensity();
}

bool NavigationNode::IsOutreachNode() const {
    for (const auto& neighbor : connected_nodes) {
        if (!neighbor->is_near_node && !neighbor->IsOutsideGoal() &&
            std::find(contour_connections.begin(), contour_connections.end(), neighbor) ==
                contour_connections.end()) {
            return true;
        }
    }
    return false;
}

NavigationNode::NavigationNode()
    : id(0),
      is_active(false),
      is_block_frontier(false),
      is_contour_match(false),
      is_odometry(false),
      is_goal(false),
      is_near_node(false),
      is_widely_near(false),
      is_merged(false),
      is_covered(false),
      is_frontier(false),
      is_finalized(false),
      is_navigation_point(false),
      is_boundary(false),
      clear_counter(0),
      node_type(NodeType::NOT_DEFINED),
      free_direction(NodeFreeDirection::UNKNOWN),
      is_block_to_goal(false),
      is_traversable(false),
      is_free_traversable(false),
      graph_score(0.f),
      estimated_total_score(0.f) {}

std::size_t NavigationEdgeHash::operator()(const std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>& edge) const {
    return std::hash<std::size_t>{}(edge.first->id) ^
           (std::hash<std::size_t>{}(edge.second->id) << 1);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
