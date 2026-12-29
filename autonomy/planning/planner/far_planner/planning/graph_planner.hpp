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
 * @file graph_planner.hpp
 * @brief Visibility-graph path search used by Scheduler.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_GRAPH_PLANNER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_GRAPH_PLANNER_HPP_

#include <memory>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/planning/planner/far_planner/common/grid.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/point.hpp"
#include "autonomy/planning/planner/far_planner/planning/graph_planner_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::GraphPlanner
 * @brief Searches the live visibility graph for a path to the current goal.
 *
 * Each cycle votes goal connections, expands reachable and free-space
 * parents from the odometry vertex, then reconstructs a path. Momentum
 * reuses the previous path while the robot is still far from the next
 * waypoint and the heading has not reversed.
 */
class GraphPlanner {
public:
    /**
     * @brief Construct an idle planner; call Initialize() before the first goal.
     */
    GraphPlanner() = default;

    /**
     * @brief Destroy the planner.
     */
    ~GraphPlanner() = default;

    /**
     * @brief Store planner thresholds and allocate the goal free-space grid.
     *
     * The grid is square, centered later on the goal, and sized to twice the
     * adjust radius at the active leaf size.
     *
     * @param[in] params Convergence, momentum, and vote thresholds.
     */
    void Initialize(const GraphPlannerParams& params);

    /**
     * @brief Apply an attemptable / free-nav command from the control channel.
     *
     * Switching modes also expires any recorded momentum path so the next
     * search cannot keep the previous free-nav result.
     *
     * @param[in] attemptable True to leave free-nav and plan through unknown space.
     */
    void SetAttemptable(bool attemptable);

    /**
     * @brief Replace the graph snapshot used by later searches.
     * @param[in] navigation_graph Current visibility-graph vertices.
     */
    void UpdateVisibilityGraph(const std::vector<NavigationNode::SharedPtr>& navigation_graph) {
        navigation_graph_ = navigation_graph;
    }

    /**
     * @brief Expand Dijkstra parents from the odometry vertex.
     *
     * The first pass marks every reachable vertex and writes attemptable
     * parents. Multi-layer goal edges scale Euclidean length by the planar
     * fraction so a vertical hop is not cheaper than the true 3D distance.
     * The second pass expands only covered vertices and writes free-space
     * parents. Invalid boundary pairs are skipped in both passes.
     *
     * @param[in] odometry_node Current robot vertex.
     * @param[in] goal_node Current goal vertex, or null when no goal is set.
     */
    void UpdateGraphTraversability(const NavigationNode::SharedPtr& odometry_node,
                                   const NavigationNode::SharedPtr& goal_node);

    /**
     * @brief Reconstruct a path from the current goal to the odometry vertex.
     *
     * A single-vertex graph returns the robot and goal directly. Arrival
     * within the converge distance reports success and resets the goal.
     * Otherwise the planner may reuse a momentum path, switch from free-nav
     * to attemptable search, or fail and clear the goal.
     *
     * @param[in] goal_node Current goal vertex.
     * @param[out] global_path Reconstructed vertex path, empty on failure.
     * @param[out] navigation_node Next waypoint along @p global_path.
     * @param[out] free_goal Goal position after free-space adjustment.
     * @param[out] is_fail True when no path can be produced.
     * @param[out] is_succeed True when the robot has reached the goal.
     * @param[out] is_free_nav True when the published path is a free-nav path.
     * @return true when a path or a momentum continuation is available.
     */
    bool PlanPathToGoal(const NavigationNode::SharedPtr& goal_node,
                        std::vector<NavigationNode::SharedPtr>& global_path,
                        NavigationNode::SharedPtr& navigation_node,
                        Point3D& free_goal,
                        bool& is_fail,
                        bool& is_succeed,
                        bool& is_free_nav);

    /**
     * @brief Vote and attach polygon edges between the goal and nearby vertices.
     *
     * Internavigation goals skip this step because they already belong to the
     * graph. A true vote adds both a polygon edge and a navigable edge.
     *
     * @param[in] goal_node Newly created or reused goal vertex.
     */
    void UpdateGoalConnections(const NavigationNode::SharedPtr& goal_node);

    /**
     * @brief Install a new goal, reusing a nearby internavigation waypoint when possible.
     *
     * The previous goal is cleared first. Non-multilayer goals snap height to
     * the nearest terrain plus vehicle height. Momentum state is reset.
     *
     * @param[in] goal Requested goal position in the world frame.
     */
    void UpdateGoal(const Point3D& goal);

    /**
     * @brief Stamp obstacle and free clouds into the goal free-space grid.
     *
     * Obstacle cells are inflated by the active obstacle inflate size. Free
     * cells occupy a 3-by-3 neighborhood. When neither cloud covers the goal,
     * a nearby same-layer internavigation waypoint marks the goal as free.
     *
     * @param[in] center Current robot or map center used only for the fallback search.
     * @param[in] obstacle_cloud Surrounding obstacle points around the goal.
     * @param[in] free_cloud Surrounding free-space points around the goal.
     */
    void UpdateFreeTerrainGrid(const Point3D& center,
                               const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
                               const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud);

    /**
     * @brief Move a blocked goal into nearby free space and out of polygons.
     *
     * Internavigation goals are left unchanged. Height may follow the previous
     * path vertex. If the original goal is not connectable in free polygons,
     * a 4-connected flood fill finds the nearest free cell. Local goals that
     * still sit inside a polygon are reprojected by ContourGraph.
     *
     * @param[in] goal_node Goal vertex whose position may be rewritten.
     * @param[in] is_adjust_height True to copy height from the recorded path.
     */
    void ReevaluateGoalPosition(const NavigationNode::SharedPtr& goal_node, bool is_adjust_height);

    /**
     * @brief Clear goal, graph, and momentum state after a reset.
     */
    void Reset();

    /**
     * @brief Live goal vertex, or null when no goal is active.
     * @return Shared pointer to the current goal node.
     */
    const NavigationNode::SharedPtr& goal_node() const { return goal_node_; }

    /**
     * @brief True when the last PlanPathToGoal() reused a recorded path.
     * @return true when the momentum counter is positive.
     */
    bool UsedLastMomentum() const { return path_momentum_counter_ > 0; }

    /**
     * @brief Original goal position, optionally with the adjusted height.
     *
     * @param[in] is_adjusted_height True to replace z with the live goal height.
     * @return Origin goal, or the zero point when no goal is active.
     */
    Point3D OriginGoalPosition(bool is_adjusted_height) const;

private:
    static constexpr char kInitBit = 0;
    static constexpr char kObstacleBit = 1;
    static constexpr char kFreeBit = 2;

    /**
     * @brief Reset search scores and parents on every vertex of @p graph.
     * @param[in] graph Vertices whose Dijkstra state is cleared.
     */
    static void ResetNodeStates(const std::vector<NavigationNode::SharedPtr>& graph);

    /**
     * @brief True when both vertices mark the shared contour edge as invalid.
     * @param[in] left_node First endpoint.
     * @param[in] right_node Second endpoint.
     * @return true when the pair must not be expanded.
     */
    static bool IsInvalidBoundary(const NavigationNode::SharedPtr& left_node,
                                  const NavigationNode::SharedPtr& right_node);

    /**
     * @brief Euclidean length of the edge between two vertices.
     * @param[in] current_node Expansion source.
     * @param[in] neighbor_node Expansion target.
     * @return 3D distance between the two positions.
     */
    static float EuclideanCost(const NavigationNode::SharedPtr& current_node,
                               const NavigationNode::SharedPtr& neighbor_node);

    /**
     * @brief True when a previously blocked goal edge may be retried.
     *
     * Odometry, unfinished near nodes, frontiers, and dynamic-environment near
     * nodes always retry. A near node whose goal vote is still shorter than
     * the vote window also retries.
     *
     * @param[in] node_node Candidate vertex.
     * @param[in] goal_node Current goal vertex.
     * @return true when the blocked flag should be ignored this cycle.
     */
    bool ShouldResetBlockStatus(const NavigationNode::SharedPtr& node_node,
                                const NavigationNode::SharedPtr& goal_node) const;

    /**
     * @brief True when @p node_node may receive a polygon vote toward the goal.
     *
     * The vertex must be reachable, and either unblocked or eligible to retry.
     * The candidate edge must be convex, leave the reduced surface directions
     * on the same layer, and stay free of contour polygons.
     *
     * @param[in] node_node Candidate graph vertex.
     * @param[in] goal_node Current goal vertex.
     * @return true when a positive polygon vote should be recorded.
     */
    bool IsValidConnectionToGoal(const NavigationNode::SharedPtr& node_node,
                                 const NavigationNode::SharedPtr& goal_node) const;

    /**
     * @brief Walk parents from the goal back to the odometry vertex.
     *
     * Concave vertices are omitted so the published path stays on convex
     * corners. Free-nav walks free_parent; attemptable search walks parent.
     *
     * @param[in] goal_node Goal vertex that holds the parent chain.
     * @param[in] is_free_nav True to reconstruct along free-space parents.
     * @param[out] global_path Path ordered from odometry to goal.
     * @return false when the goal or its parent chain is missing.
     */
    bool ReconstructPath(const NavigationNode::SharedPtr& goal_node, bool is_free_nav,
                         std::vector<NavigationNode::SharedPtr>& global_path) const;

    /**
     * @brief First path vertex farther than the converge distance from the robot.
     *
     * @param[in] global_path Path ordered from odometry to goal.
     * @param[in] goal_node Fallback waypoint when the path is shorter than two vertices.
     * @return Next navigation waypoint.
     */
    NavigationNode::SharedPtr NextNavigationWaypoint(
        const std::vector<NavigationNode::SharedPtr>& global_path,
        const NavigationNode::SharedPtr& goal_node) const;

    /**
     * @brief Store a newly planned path as the momentum baseline.
     * @param[in] global_path Path just accepted by PlanPathToGoal().
     */
    void RecordPath(const std::vector<NavigationNode::SharedPtr>& global_path);

    /**
     * @brief Recenter the goal free-space grid on @p center.
     * @param[in] center World position that becomes the grid center.
     */
    void ResetFreeTerrainGridOrigin(const Point3D& center);

    /**
     * @brief Clear the live goal vertex and internavigation reuse flag.
     */
    void ResetGoal();

    GraphPlannerParams params_;
    NavigationNode::SharedPtr odometry_node_;
    NavigationNode::SharedPtr goal_node_;
    Point3D origin_goal_position_;
    bool is_use_internavigation_goal_ = false;
    bool command_is_free_nav_ = false;
    bool is_goal_in_freespace_ = false;
    bool is_terrain_associated_ = false;
    bool is_goal_initialized_ = false;
    std::vector<NavigationNode::SharedPtr> navigation_graph_;
    bool is_free_nav_goal_ = false;

    std::vector<NavigationNode::SharedPtr> recorded_path_;
    Point3D next_waypoint_;
    int path_momentum_counter_ = 0;
    bool is_global_path_initialized_ = false;
    float last_waypoint_distance_ = 0.f;
    Point3D last_planning_odometry_;

    Point3D grid_center_;
    std::unique_ptr<Grid<char>> free_terrain_grid_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PLANNING_GRAPH_PLANNER_HPP_
