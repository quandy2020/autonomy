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
 * @file node_query.hpp
 * @brief Range tests, stack helpers, and vote tallies for navigation nodes.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_NODE_QUERY_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_NODE_QUERY_HPP_

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::NodeQuery
 * @brief Range tests, stack helpers, and vote tallies for navigation nodes.
 */
class NodeQuery {
public:
    NodeQuery() = delete;

    /**
     * @brief True if `element` occurs in `stack`.
     * @tparam T Element type.
     * @param[in] element Value to find.
     * @param[in] stack Sequence to search.
     * @return true when `element` is present.
     */
    template <typename T>
    static bool IsTypeInStack(const T& element, const std::vector<T>& stack) {
        return std::find(stack.begin(), stack.end(), element) != stack.end();
    }

    /**
     * @brief Erase every occurrence of `node` from `stack`.
     * @param[in] node Node to remove.
     * @param[in,out] stack Sequence to edit.
     */
    static void EraseNodeFromStack(const NavigationNode::SharedPtr& node, std::vector<NavigationNode::SharedPtr>& stack);

    /**
     * @brief True if `point` is within `height` of the robot z.
     * @tparam Point Type with CoordinateZ.
     * @param[in] point Query point.
     * @param[in] height Height tolerance.
     * @return true when the point shares the robot floor band.
     */
    template <typename Point>
    static bool IsPointInToleratedHeight(
        const Point& point,
        float height = PlannerContext::Active().height_tolerance) {
        return std::abs(Point3D::CoordinateZ(point) - PlannerContext::Active().robot_position.z()) <
               height;
    }

    /**
     * @brief True if multilayer mode is off or the two nodes share a floor.
     * @tparam FirstNode Pointer-like node type.
     * @tparam SecondNode Pointer-like node type.
     * @param[in] left First node.
     * @param[in] right Second node.
     * @return true when the nodes may connect across height.
     */
    template <typename FirstNode, typename SecondNode>
    static bool IsAtSameLayer(const FirstNode& left, const SecondNode& right) {
        if (PlannerContext::Active().is_multi_layer &&
            std::abs(left->position.z() - right->position.z()) >
                PlannerContext::Active().height_tolerance) {
            return false;
        }
        return true;
    }

    /**
     * @brief True if the point is inside the local sensor cylinder.
     * @param[in] point Query point.
     * @param[in] is_large_height True to add height_voxel to the height band.
     * @return true when the point is in local range.
     */
    static bool IsPointInLocalRange(const Point3D& point, bool is_large_height = false);

    /**
     * @brief True if the point is inside the margin cylinder.
     * @param[in] point Query point.
     * @return true when the point is in margin range.
     */
    static bool IsPointInMarginRange(const Point3D& point);

    /**
     * @brief Node version of IsPointInLocalRange.
     * @param[in] node Query node.
     * @param[in] is_large_height True to add height_voxel to the height band.
     * @return true when the node is in local range.
     */
    static bool IsNodeInLocalRange(const NavigationNode::SharedPtr& node, bool is_large_height = false) {
        return NodeQuery::IsPointInLocalRange(node->position, is_large_height);
    }

    /**
     * @brief True if the node is inside the extended contour-match range.
     * @param[in] node Query node.
     * @return true when the node is in the extended match cylinder.
     */
    static bool IsNodeInExtendedMatchRange(const NavigationNode::SharedPtr& node) {
        return NodeQuery::IsPointInToleratedHeight(node->position,
                                        PlannerContext::Active().height_tolerance * 1.5f) &&
               (node->position - PlannerContext::Active().odometry_position).SquaredNorm() <
                   PlannerContext::Active().sensor_range *
                       PlannerContext::Active().sensor_range;
    }

    /**
     * @brief Majority vote over a 0/1 history.
     * @param[in] votes Vote history.
     * @param[in] is_balanced True for a 1/2 threshold, false for 1/3.
     * @return true when the vote passes.
     */
    static bool IsVoteTrue(const std::deque<int>& votes, bool is_balanced = true);

    /**
     * @brief Rank of `count` in a descending vote list.
     * @param[in] count Vote count to rank.
     * @param[in] ordered_votes Counts sorted descending.
     * @return Zero-based rank.
     */
    static int VoteRankInVotes(int count, const std::vector<int>& ordered_votes);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_NODE_QUERY_HPP_
