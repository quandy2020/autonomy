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
 * @file navigation_node.hpp
 * @brief Navigation vertex of the FAR visibility graph.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_NAVIGATION_NODE_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_NAVIGATION_NODE_HPP_

#include <deque>
#include <functional>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "autonomy/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/common/contour_node.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/** @brief Terrain association of a navigation node. */
enum NodeType {
    NOT_DEFINED = 0,  ///< Terrain class has not been assigned yet.
    GROUND = 1,       ///< Node sits on traversable ground.
    AIR = 2           ///< Node is above the terrain surface.
};

/**
 * @class autonomy::planning::planner::far_planner::NavigationNode
 * @brief Visibility-graph vertex with contour match, votes, and search scores.
 */
class NavigationNode {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(NavigationNode)

    /**
     * @class autonomy::planning::planner::far_planner::NavigationNode::Equal
     * @brief Equality of two nodes by stable id.
     */
    class Equal {
    public:
        /**
         * @brief Compare two nodes by id.
         * @param[in] left Left-hand node.
         * @param[in] right Right-hand node.
         * @return true when both nodes share the same id.
         */
        bool operator()(const SharedPtr& left, const SharedPtr& right) const;
    };

    /**
     * @class autonomy::planning::planner::far_planner::NavigationNode::Hash
     * @brief Hash a node by stable id.
     */
    class Hash {
    public:
        /**
         * @brief Hash the node id.
         * @param[in] node Node to hash.
         * @return Hash of `node->id`.
         */
        std::size_t operator()(const SharedPtr& node) const;
    };

    /**
     * @class autonomy::planning::planner::far_planner::NavigationNode::GraphScoreGreater
     * @brief Max-heap comparator on `graph_score`.
     */
    class GraphScoreGreater {
    public:
        /**
         * @brief True if `left` has a larger graph score than `right`.
         * @param[in] left Left-hand node.
         * @param[in] right Right-hand node.
         * @return true when `left` should sink below `right` in a min-heap of scores.
         */
        bool operator()(const SharedPtr& left, const SharedPtr& right) const;
    };

    /**
     * @class autonomy::planning::planner::far_planner::NavigationNode::EstimatedTotalScoreGreater
     * @brief Max-heap comparator on `estimated_total_score`.
     */
    class EstimatedTotalScoreGreater {
    public:
        /**
         * @brief True if `left` has a larger estimated total score than `right`.
         * @param[in] left Left-hand node.
         * @param[in] right Right-hand node.
         * @return true when `left` should sink below `right` in a min-heap of scores.
         */
        bool operator()(const SharedPtr& left, const SharedPtr& right) const;
    };

    /**
     * @class autonomy::planning::planner::far_planner::NavigationNode::IntensityLess
     * @brief Sort nodes by ascending position intensity.
     */
    class IntensityLess {
    public:
        /**
         * @brief True if `left` has a smaller intensity than `right`.
         * @param[in] left Left-hand node.
         * @param[in] right Right-hand node.
         * @return true when `left` precedes `right` by intensity.
         */
        bool operator()(const SharedPtr& left, const SharedPtr& right) const;
    };

    /**
     * @brief Construct a node with cleared flags, empty votes, and zero scores.
     */
    NavigationNode();

    /**
     * @brief True for odometry or navigation-point nodes that skip obstacle checks.
     * @return true when the node is a free navigation vertex.
     */
    bool IsFreeNavigationNode() const { return is_odometry || is_navigation_point; }

    /**
     * @brief True for odometry or goal nodes that are never deleted as dynamic.
     * @return true when the node is static.
     */
    bool IsStaticNode() const { return is_odometry || is_goal; }

    /**
     * @brief True for a goal node that is not also a navigation point.
     * @return true when the node is an external goal.
     */
    bool IsOutsideGoal() const { return is_goal && !is_navigation_point; }

    /**
     * @brief True if a neighbor lies outside the local set and is not a contour edge.
     * @return true when the node reaches outside the local graph.
     */
    bool IsOutreachNode() const;

    // Stable node identifier.
    std::size_t id;
    // World-frame position.
    Point3D position;
    // Local free-space surface directions at this vertex.
    std::pair<Point3D, Point3D> surface_directions;
    // Recent positions used to filter the node location.
    std::deque<Point3D> position_history;
    // Recent surface-direction pairs used to filter convexity.
    std::deque<std::pair<Point3D, Point3D>> surface_direction_history;
    // Matched contour vertex, or null when unmatched.
    ContourNode::SharedPtr contour_node;
    // True while the node is kept in the live graph.
    bool is_active;
    // True if this frontier is blocked by a nearby obstacle.
    bool is_block_frontier;
    // True after a successful contour match.
    bool is_contour_match;
    // True for the robot odometry vertex.
    bool is_odometry;
    // True for the current goal vertex.
    bool is_goal;
    // True if the node lies inside the near sensor range.
    bool is_near_node;
    // True if the node lies inside the wider near range.
    bool is_widely_near;
    // True after the node is merged into another vertex.
    bool is_merged;
    // True if the surrounding terrain has been observed.
    bool is_covered;
    // True if the node is a convex exploration frontier.
    bool is_frontier;
    // True after position and surface filters have settled.
    bool is_finalized;
    // True for an internavigation waypoint.
    bool is_navigation_point;
    // True for a node extracted from the local map boundary.
    bool is_boundary;
    // Consecutive frames the node has been marked for clearance.
    int clear_counter;
    // History of frontier classification votes.
    std::deque<int> frontier_votes;
    // Neighbor ids whose contour edge is rejected.
    std::unordered_set<std::size_t> invalid_boundary;
    // Visibility-graph neighbors.
    std::vector<SharedPtr> connected_nodes;
    // Neighbors connected along a matched polygon edge.
    std::vector<SharedPtr> polygon_connections;
    // Neighbors connected along a contour edge.
    std::vector<SharedPtr> contour_connections;
    // Per-neighbor contour-match vote history.
    std::unordered_map<std::size_t, std::deque<int>> contour_votes;
    // Per-neighbor polygon-edge vote history.
    std::unordered_map<std::size_t, std::deque<int>> edge_votes;
    // Candidate contour neighbors awaiting a vote.
    std::vector<SharedPtr> potential_contours;
    // Candidate polygon-edge neighbors awaiting a vote.
    std::vector<SharedPtr> potential_edges;
    // Neighbors connected by a recorded trajectory.
    std::vector<SharedPtr> trajectory_connections;
    // Per-neighbor trajectory connection counts.
    std::unordered_map<std::size_t, std::size_t> trajectory_votes;
    // Per-neighbor terrain connectivity counts.
    std::unordered_map<std::size_t, std::size_t> terrain_votes;
    // Ground / air classification.
    NodeType node_type;
    // Convex / concave / pillar classification.
    NodeFreeDirection free_direction;
    // True if the current path to the goal is blocked at this node.
    bool is_block_to_goal;
    // True if the node is reachable from odometry on the visibility graph.
    bool is_traversable;
    // True if the node is reachable without leaving free space.
    bool is_free_traversable;
    // Cost-to-come used by graph search.
    float graph_score;
    // graph_score plus the heuristic to the goal.
    float estimated_total_score;
    // Parent on the visibility-graph search tree.
    SharedPtr parent;
    // Parent on the free-space search tree.
    SharedPtr free_parent;
};

/**
 * @class autonomy::planning::planner::far_planner::NavigationEdgeHash
 * @brief Mix the two endpoint ids of a navigation edge.
 */
class NavigationEdgeHash {
public:
    /**
     * @brief Hash an ordered pair of navigation-node endpoints.
     * @param[in] edge Edge whose endpoint ids are mixed.
     * @return Combined hash of the two node ids.
     */
    std::size_t operator()(
        const std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>& edge) const;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_NAVIGATION_NODE_HPP_
