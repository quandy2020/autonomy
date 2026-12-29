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
 * @file dynamic_graph.hpp
 * @brief Dynamic visibility graph that grows, votes, and prunes FAR vertices.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_DYNAMIC_GRAPH_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_DYNAMIC_GRAPH_HPP_

#include <algorithm>
#include <cmath>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "autonomy/common/logging.hpp"
#include "autonomy/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_operations.hpp"
#include "autonomy/planning/planner/far_planner/common/geometry.hpp"
#include "autonomy/planning/planner/far_planner/common/node_query.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/common/surface_direction.hpp"
#include "autonomy/planning/planner/far_planner/contour/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/graph/parameter_handler.hpp"
#include "autonomy/planning/planner/far_planner/perception/map_handler.hpp"
#include "autonomy/planning/planner/far_planner/perception/terrain_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
class StaticSnapshot;

/**
 * @class autonomy::planning::planner::far_planner::DynamicGraph
 * @brief Incremental visibility graph of contour corners, internavigation
 *        waypoints, and the robot vertex.
 *
 * Each update extracts new vertices, votes polygon / contour / trajectory
 * edges, and prunes false-positive corners. Process-wide statics hold the
 * live graph so original FAR modules can share it; StaticSnapshot swaps
 * those statics when Scheduler instances switch.
 */
class DynamicGraph {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(DynamicGraph)

    /**
     * @brief Construct an idle graph.
     *
     * Call Initialize() before the first pose or graph update. The live
     * vertex list and id map stay empty until then.
     */
    DynamicGraph() = default;

    /**
     * @brief Destroy the graph.
     *
     * Process-wide statics are not cleared here. Scheduler or ResetCurrentGraph()
     * owns that lifetime.
     */
    ~DynamicGraph() = default;

    /**
     * @brief Store parameters and initialize the local terrain planner.
     *
     * Copies vote, filter, and frontier thresholds, caches the cosine of the
     * similar-connection heading, and starts TerrainPlanner with the active
     * PlannerContext voxel size, near radius, and inflate size.
     *
     * @param[in] params Vote, filter, and frontier thresholds loaded from
     *            Scheduler and PlannerContext.
     */
    void Initialize(const ParameterHandler& params);

    /**
     * @brief Move the odometry vertex to the current robot position.
     *
     * Creates the odometry vertex on the first call and inserts it into the
     * global graph. Later calls push the new pose through the position filter
     * and refresh PlannerContext::odometry_position.
     *
     * @param[in] robot_position Robot position in the world frame.
     */
    void UpdateRobotPosition(const Point3D& robot_position);

    /**
     * @brief Extract new navigation vertices from unmatched contour corners.
     *
     * May also insert an internavigation waypoint when NeedsNavigationPoint()
     * is true. Created vertices are stored in new_nodes() and are not yet
     * added to the global graph; UpdateNavigationGraph() inserts them.
     *
     * @param[in] new_contour_nodes Contour vertices that are not yet matched
     *            to a navigation vertex.
     * @return true if at least one new navigation vertex was created.
     */
    bool ExtractGraphNodes(const std::vector<ContourNode::SharedPtr>& new_contour_nodes);

    /**
     * @brief Re-evaluate vertices and edges, then insert the new vertices.
     *
     * When the graph is not frozen, unmatched corners are rechecked, trajectory
     * edges are retested with the terrain planner, near vertices reconnect, and
     * frontier / coverage labels are refreshed. Odometry visibility is always
     * updated. Merged vertices are removed at the end of the cycle.
     *
     * @param[in] new_nodes Newly extracted navigation vertices from
     *            ExtractGraphNodes().
     * @param[in] is_freeze_graph True to skip visibility updates except the
     *            robot vertex. Used while the graph is held still.
     * @param[out] clear_nodes Vertices whose miss counter expired and that
     *            should be treated as false positives.
     */
    void UpdateNavigationGraph(const std::vector<NavigationNode::SharedPtr>& new_nodes,
                               bool is_freeze_graph,
                               std::vector<NavigationNode::SharedPtr>& clear_nodes);

    /**
     * @brief Refresh near, wide-near, margin, and internavigation stacks.
     *
     * Clears the previous stacks, activates decoded vertices that have become
     * reachable, classifies every live vertex by range, then selects the
     * nearest internavigation waypoint that still connects to the robot.
     */
    void UpdateGlobalNearNodes();

    /**
     * @brief Append a failed polygon vote for the vertex pair.
     *
     * Does nothing if the pair has never been voted. When @p is_reset is true,
     * both queues are cleared before the failed vote is appended, then trimmed
     * to @p queue_size.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] queue_size Maximum vote-queue length. Odometry pairs use a
     *            shorter queue than contour pairs.
     * @param[in] is_reset True to clear both queues before voting.
     */
    static void DeletePolygonVote(const NavigationNode::SharedPtr& left_node,
                                  const NavigationNode::SharedPtr& right_node,
                                  int queue_size,
                                  bool is_reset = false);

    /**
     * @brief Append a successful polygon vote for the vertex pair.
     *
     * Creates both vote queues and potential-edge links on the first vote.
     * Later votes append 1 and trim the queues to @p queue_size.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] queue_size Maximum vote-queue length.
     * @param[in] is_reset True to clear both queues before voting.
     */
    static void RecordPolygonVote(const NavigationNode::SharedPtr& left_node,
                                  const NavigationNode::SharedPtr& right_node,
                                  int queue_size,
                                  bool is_reset = false);

    /**
     * @brief Restore a fully voted polygon edge when importing a graph.
     *
     * Fills both vote queues with successful votes of length @p queue_size and
     * inserts the undirected polygon edge. Existing vote queues are left
     * unchanged.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] queue_size Vote-queue length written into both vertices.
     */
    static void FillPolygonEdgeConnection(const NavigationNode::SharedPtr& left_node,
                                          const NavigationNode::SharedPtr& right_node,
                                          int queue_size);

    /**
     * @brief Restore a fully voted contour edge when importing a graph.
     *
     * Fills both contour vote queues with successful votes, records the pair
     * as potential contours, and inserts the undirected contour edge.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] queue_size Vote-queue length written into both vertices.
     */
    static void FillContourConnection(const NavigationNode::SharedPtr& left_node,
                                      const NavigationNode::SharedPtr& right_node,
                                      int queue_size);

    /**
     * @brief Restore a trajectory edge when importing a graph.
     *
     * Inserts a zero miss counter on both vertices and the undirected
     * trajectory link. Existing trajectory votes are left unchanged.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static void FillTrajectoryConnection(const NavigationNode::SharedPtr& left_node,
                                         const NavigationNode::SharedPtr& right_node);

    /**
     * @brief True if the terrain between two vertices is traversable.
     *
     * Inactive vertices skip the terrain test. A steep vertical span, a missing
     * height sample, or a large height residual rejects the connection. Non-
     * contour queries also accumulate terrain miss votes.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] is_contour True when the query is a contour edge. Contour
     *            queries skip terrain voting and accept a previously recorded
     *            contour pair.
     * @return true if the connection is accepted on terrain.
     */
    static bool IsOnTerrainConnection(const NavigationNode::SharedPtr& left_node,
                                      const NavigationNode::SharedPtr& right_node,
                                      bool is_contour);

    /**
     * @brief Fill the frontier vote queue when importing a decoded vertex.
     *
     * When @p is_frontier is true, the queue is filled with successful votes of
     * length FinalizeThreshold(). A non-frontier import leaves the queue empty.
     *
     * @param[in] node Vertex to update.
     * @param[in] is_frontier True to fill the queue with successful votes.
     */
    static inline void FillFrontierVotes(const NavigationNode::SharedPtr& node, bool is_frontier) {
        if (is_frontier) {
            std::deque<int> vote_queue(graph_params_.FinalizeThreshold(), 1);
            node->frontier_votes = vote_queue;
        }
    }

    /**
     * @brief True if the point sits on the local terrain surface.
     *
     * Compares the point height against the sampled terrain height plus the
     * vehicle height. The residual must stay inside height_tolerance.
     *
     * @param[in] point Query position in the world frame.
     * @return true when the height residual is within tolerance.
     */
    static inline bool IsPointOnTerrain(const Point3D& point) {
        bool unused_match = false;
        const float terrain_height = MapHandler::TerrainHeightOfPoint(point, unused_match, true);
        return std::abs(point.z() - terrain_height - PlannerContext::Active().vehicle_height) <
               PlannerContext::Active().height_tolerance;
    }

    /**
     * @brief True if neither vertex is concave.
     *
     * A concave corner faces into an obstacle and cannot form a convex
     * visibility edge. Pillar, convex, and unknown labels are accepted.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when a convex connection is allowed.
     */
    static inline bool IsConvexConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        return left_node->free_direction != NodeFreeDirection::CONCAVE &&
               right_node->free_direction != NodeFreeDirection::CONCAVE;
    }

    /**
     * @brief Increment the terrain miss counter for a rejected edge.
     *
     * Creates the counter at 1 on the first miss. Later misses increment until
     * the counter reaches twice FinalizeThreshold().
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void RemoveInvalidTerrainConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        const auto it1 = left_node->terrain_votes.find(right_node->id);
        if (it1 == left_node->terrain_votes.end()) {
            left_node->terrain_votes.insert({right_node->id, 1});
            right_node->terrain_votes.insert({left_node->id, 1});
        } else if (int(it1->second) < graph_params_.FinalizeThreshold() * 2) {
            const auto it2 = right_node->terrain_votes.find(left_node->id);
            ++it1->second;
            ++it2->second;
        }
    }

    /**
     * @brief Decrement the terrain miss counter after a successful sample.
     *
     * Does nothing if the pair has never failed a terrain test. The counter
     * stops at zero.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void RecordValidTerrainConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        const auto it1 = left_node->terrain_votes.find(right_node->id);
        if (it1 == left_node->terrain_votes.end()) return;
        if (it1->second > 0) {
            const auto it2 = right_node->terrain_votes.find(left_node->id);
            --it1->second;
            --it2->second;
        }
    }

    /**
     * @brief Allocate a navigation vertex at the given position.
     *
     * Clears votes and connections, assigns a unique id, and seeds the
     * position history. Odometry, internavigation, and goal vertices start
     * covered. Internavigation vertices also start finalized.
     *
     * @param[in] point World-frame position.
     * @param[out] node Created vertex. Replaced even if it previously held a
     *             pointer.
     * @param[in] is_odometry True for the robot vertex.
     * @param[in] is_navigation_point True for an internavigation waypoint.
     * @param[in] is_goal True for the goal vertex.
     * @param[in] is_boundary True for a local-map boundary vertex.
     */
    static inline void CreateNavigationNodeFromPoint(const Point3D& point, NavigationNode::SharedPtr& node, bool is_odometry,
                                              bool is_navigation_point = false, bool is_goal = false, bool is_boundary = false)
    {
        node = NavigationNode::make_shared();
        node->position_history.clear();
        node->surface_direction_history.clear();
        node->contour_node = nullptr;
        node->is_active = true;
        node->is_block_frontier = false;
        node->is_contour_match = false;
        node->is_odometry = is_odometry;
        node->is_near_node = true;
        node->is_widely_near = true;
        node->is_merged = false;
        node->is_covered  = (is_odometry || is_navigation_point || is_goal) ? true : false;
        node->is_frontier = false;
        node->is_finalized = is_navigation_point ? true : false;
        node->is_navigation_point = is_navigation_point;
        node->is_boundary = is_boundary;
        node->is_goal = is_goal;
        node->clear_counter = 0;
        node->frontier_votes.clear();
        node->invalid_boundary.clear();
        node->connected_nodes.clear();
        node->polygon_connections.clear();
        node->contour_connections.clear();
        node->contour_votes.clear();
        node->potential_contours.clear();
        node->trajectory_connections.clear();
        node->trajectory_votes.clear();
        node->terrain_votes.clear();
        node->free_direction = (is_odometry || is_navigation_point) ? NodeFreeDirection::PILLAR : NodeFreeDirection::UNKNOWN;
        node->is_block_to_goal = false;
        node->graph_score = PlannerContext::Active().kInfinity;
        node->estimated_total_score = PlannerContext::Active().kInfinity;
        node->is_traversable = true;
        node->is_free_traversable = true;
        node->parent              = nullptr;
        node->free_parent         = nullptr;
        InitializeNodePosition(node, point);
        AssignGlobalNodeId(node);
    }

    /**
     * @brief Drop visibility, polygon, and potential edges of a vertex.
     *
     * Removes the reverse links on every neighbor and erases the matching
     * vote queues. Contour and trajectory edges are left intact; those are
     * cleared by ClearContourConnections() and ClearTrajectoryConnections().
     *
     * @param[in] node Vertex whose visibility edges should be removed. A null
     *            pointer is ignored.
     */
    static inline void ClearNodeConnections(const NavigationNode::SharedPtr& node) {
        if (node == nullptr) return;
        for (const auto& connected_node: node->connected_nodes) {
            NodeQuery::EraseNodeFromStack(node, connected_node->connected_nodes);
        }
        for (const auto& polygon_node: node->polygon_connections) {
            NodeQuery::EraseNodeFromStack(node, polygon_node->polygon_connections);
        }
        for (const auto& potential_node : node->potential_edges) {
            NodeQuery::EraseNodeFromStack(node, potential_node->potential_edges);
            potential_node->edge_votes.erase(node->id);
        }
        node->connected_nodes.clear();
        node->polygon_connections.clear();
        node->edge_votes.clear();
        node->potential_edges.clear();
    }

    /**
     * @brief Remove a goal vertex from the live graph.
     *
     * Clears visibility edges, then drops the vertex from the global list.
     * A goal vertex is not expected to hold contour edges; a debug error is
     * logged if any remain.
     *
     * @param[in] node Goal vertex to remove.
     */
    static inline void ClearGoalNode(const NavigationNode::SharedPtr& node) {
        ClearNodeConnections(node);
        if (!node->contour_connections.empty()) {
            AERROR << "DG: Goal node should not have contour connections.";
        }
        NodeQuery::EraseNodeFromStack(node, global_graph_nodes_);
    }

    /**
     * @brief Append a vertex to the global graph.
     *
     * A null pointer is ignored. In debug mode a null insert is logged.
     *
     * @param[in] node Vertex to insert.
     */
    static inline void AddNodeToGraph(const NavigationNode::SharedPtr& node) {
        if (node != nullptr) {
            global_graph_nodes_.push_back(node);
        } else if (PlannerContext::Active().is_debug) {
            AERROR << "DG: exist new node pointer is null, fails to add into graph";
        }
    }

    /**
     * @brief Add an undirected polygon edge if it is not already present.
     *
     * Self-loops are ignored. The edge is stored on both vertices.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void AddPolygonEdge(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        if (left_node == right_node) return;
        if (!NodeQuery::IsTypeInStack(right_node, left_node->polygon_connections) &&
            !NodeQuery::IsTypeInStack(left_node, right_node->polygon_connections))
        {
            left_node->polygon_connections.push_back(right_node);
            right_node->polygon_connections.push_back(left_node);
        }
    }

    /**
     * @brief Erase the undirected polygon edge between two vertices.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void ErasePolygonEdge(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        NodeQuery::EraseNodeFromStack(right_node, left_node->polygon_connections);
        NodeQuery::EraseNodeFromStack(left_node, right_node->polygon_connections);
    }

    /**
     * @brief Add an undirected visibility edge if it is not already present.
     *
     * Self-loops are ignored. The edge is stored on both vertices in
     * connected_nodes.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void AddEdge(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        if (left_node == right_node) return;
        if (!NodeQuery::IsTypeInStack(right_node, left_node->connected_nodes) &&
            !NodeQuery::IsTypeInStack(left_node, right_node->connected_nodes))
        {
            left_node->connected_nodes.push_back(right_node);
            right_node->connected_nodes.push_back(left_node);
        }
    }

    /**
     * @brief Erase the undirected visibility edge between two vertices.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void EraseEdge(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        NodeQuery::EraseNodeFromStack(right_node, left_node->connected_nodes);
        NodeQuery::EraseNodeFromStack(left_node, right_node->connected_nodes);
    }

    /**
     * @brief Look up a live vertex by its stable id.
     *
     * @param[in] id Vertex id assigned by AssignGlobalNodeId().
     * @return Matching vertex, or null if the id is unknown.
     */
    static inline NavigationNode::SharedPtr NavigationNodeFromId(const std::size_t id) {
        const auto it = node_index_map_.find(id);
        return it != node_index_map_.end() ? it->second : nullptr;
    }

    /**
     * @brief Drop every vertex, vote, and internavigation pointer.
     *
     * Resets the id tracker, clears all range stacks, and empties the global
     * graph. Callers must recreate the odometry vertex afterwards.
     */
    inline void ResetCurrentGraph() {
        odometry_node_     = nullptr;
        current_navigation_node_  = nullptr;
        last_navigation_node_ = nullptr;

        id_tracker_         = 0;
        is_bridge_navigation_ = false;
        last_connection_position_   = Point3D(0,0,0);

        node_index_map_.clear();
        near_navigation_nodes_.clear();
        wide_near_nodes_.clear();
        extended_match_nodes_.clear();
        margin_near_nodes_.clear();
        nearby_navigation_nodes_.clear();
        surrounding_navigation_nodes_.clear();
        out_contour_nodes_.clear();
        out_of_range_contour_map_.clear();
        new_nodes_.clear();
        global_graph_nodes_.clear();
    }

    /**
     * @brief Live odometry vertex.
     *
     * @return Odometry vertex, or null before the first UpdateRobotPosition().
     */
    const NavigationNode::SharedPtr odometry_node() const { return odometry_node_; }

    /**
     * @brief All live navigation vertices.
     *
     * Includes the odometry vertex, contour corners, internavigation
     * waypoints, and the goal when present.
     *
     * @return Global graph. The reference stays valid until the next reset
     *         or StaticSnapshot swap.
     */
    const std::vector<NavigationNode::SharedPtr>& navigation_graph() const {
        return global_graph_nodes_;
    }

    /**
     * @brief Vertices inside the extended match range.
     *
     * These vertices are candidates for corner re-evaluation in
     * UpdateNavigationGraph().
     *
     * @return Extended match stack.
     */
    const std::vector<NavigationNode::SharedPtr>& extended_match_nodes() const {
        return extended_match_nodes_;
    }

    /**
     * @brief Contour vertices that left the near range but still hold votes.
     *
     * Each entry remains until its remaining lifetime expires or the vertex
     * re-enters the near range.
     *
     * @return Out-of-range contour vertices.
     */
    const std::vector<NavigationNode::SharedPtr>& out_of_range_contour_nodes() const {
        return out_contour_nodes_;
    }

    /**
     * @brief Vertices extracted in the latest ExtractGraphNodes() call.
     *
     * @return New vertices. Empty when the last extraction produced nothing.
     */
    const std::vector<NavigationNode::SharedPtr>& new_nodes() const { return new_nodes_; }

    /**
     * @brief Previous internavigation waypoint.
     *
     * Trajectory edges grow from this vertex to the current internavigation
     * waypoint.
     *
     * @return Last navigation vertex, or null before the first waypoint.
     */
    const NavigationNode::SharedPtr& last_navigation_node() const {
        return last_navigation_node_;
    }


private:
    friend class StaticSnapshot;
    // Latest robot position in the world frame.
    Point3D robot_position_;
    // Live odometry vertex.
    NavigationNode::SharedPtr odometry_node_ = nullptr;
    // Internavigation waypoint currently used by the robot.
    NavigationNode::SharedPtr current_navigation_node_ = nullptr;
    // Previous internavigation waypoint, used to grow trajectory edges.
    NavigationNode::SharedPtr last_navigation_node_ = nullptr;
    // Vertices extracted in the latest ExtractGraphNodes call.
    std::vector<NavigationNode::SharedPtr> new_nodes_;
    // Active vertices inside the near sensor range.
    std::vector<NavigationNode::SharedPtr> near_navigation_nodes_;
    // Vertices inside the wider near range.
    std::vector<NavigationNode::SharedPtr> wide_near_nodes_;
    // Vertices inside the extended match range.
    std::vector<NavigationNode::SharedPtr> extended_match_nodes_;
    // Active vertices between the near and extended ranges.
    std::vector<NavigationNode::SharedPtr> margin_near_nodes_;
    // Internavigation waypoints inside the near range.
    std::vector<NavigationNode::SharedPtr> nearby_navigation_nodes_;
    // Internavigation waypoints inside half the local plan range.
    std::vector<NavigationNode::SharedPtr> surrounding_navigation_nodes_;
    // Contour vertices that left the near range but still hold votes.
    std::vector<NavigationNode::SharedPtr> out_contour_nodes_;
    // Cosine of the similar-connection heading threshold.
    float connect_angle_cosine_;
    // Cosine of the surface-direction noise angle.
    float noise_angle_cosine_;
    // True when the next internavigation vertex should be a bridge.
    bool is_bridge_navigation_ = false;
    // Robot position at the last internavigation insertion.
    Point3D last_connection_position_;

    // Vote, filter, and frontier thresholds.
    static ParameterHandler graph_params_;
    // Next unique vertex id.
    static std::size_t id_tracker_;
    // All live navigation vertices.
    static std::vector<NavigationNode::SharedPtr> global_graph_nodes_;
    // Vertex lookup by id.
    static std::unordered_map<std::size_t, NavigationNode::SharedPtr> node_index_map_;
    // Out-of-range contour vertices and the neighbors they reached.
    static std::unordered_map<NavigationNode::SharedPtr, std::pair<int, std::unordered_set<NavigationNode::SharedPtr>>> out_of_range_contour_map_;

    // Local terrain planner used to re-evaluate trajectory edges.
    TerrainPlanner terrain_planner_;
    // Parameters forwarded to terrain_planner_.
    TerrainPlannerParams terrain_params_;

    /**
     * @brief True if two vertices currently form a traversable visibility edge.
     *
     * Votes contour and polygon edges, then accepts the pair when the polygon
     * vote succeeds and no shorter similar-heading edge already exists.
     * Trajectory links and tight odometry gaps around contour edges can still
     * accept the pair after a failed polygon vote.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] is_check_contour True to also vote the contour edge.
     * @return true when the visibility edge should be kept.
     */
    bool IsValidConnection(const NavigationNode::SharedPtr& left_node,
                           const NavigationNode::SharedPtr& right_node,
                           bool is_check_contour);

    /**
     * @brief Add or erase both the polygon edge and the visibility edge.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @param[in] is_connected True to add both edges, false to erase them.
     */
    static void SetVisibilityConnection(const NavigationNode::SharedPtr& left_node,
                                        const NavigationNode::SharedPtr& right_node,
                                        bool is_connected);


    /**
     * @brief True if the candidate edge leaves both vertices through free space.
     *
     * Odometry-to-frontier pairs are always accepted. Otherwise the heading
     * from each non-pillar vertex must lie outside the reduced surface
     * directions of that vertex.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when both headings leave free space.
     */
    bool IsInDirectConstraint(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node);

    /**
     * @brief True if the candidate contour edge follows both surface directions.
     *
     * Free navigation vertices cannot form a contour edge. A finalized
     * non-pillar vertex whose heading leaves the contour direction pair
     * rejects the edge and may reset its filters when it has fewer than two
     * contour neighbors.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when both headings follow the contour.
     */
    bool IsInContourDirectionConstraint(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node);

    /**
     * @brief True if a new internavigation waypoint should be inserted.
     *
     * Inserts the first waypoint immediately. Later insertions happen when the
     * current waypoint is out of range, a bridge is required, or nearby
     * waypoints are farther than the navigation clearance. The last insertion
     * pose is refreshed when the robot has moved far enough or the odometry
     * vote succeeded.
     *
     * @return true when ExtractGraphNodes() should create a waypoint.
     */
    bool NeedsNavigationPoint();

    /**
     * @brief Vote and return whether the vertex is currently a frontier.
     *
     * Contour-matched vertices vote 1 only when they are uncovered convex
     * corners on a large enough polygon. The queue is trimmed to
     * FinalizeThreshold(). A newly accepted frontier must also sit near newly
     * observed points.
     *
     * @param[in] node Vertex to vote.
     * @return true when the frontier vote currently succeeds.
     */
    bool IsFrontierNode(const NavigationNode::SharedPtr& node);

    /**
     * @brief Refresh convex / concave labels from the matched contour.
     *
     * Pillar polygons and unmatched vertices are left unchanged. Otherwise a
     * probe point is stepped along the surface topology direction and tested
     * against the contour polygon.
     *
     * @param[in] node Vertex whose free_direction should be updated.
     */
    void ReevaluateConvexity(const NavigationNode::SharedPtr& node);


    /**
     * @brief True if either endpoint already has a shorter edge in a similar heading.
     *
     * Odometry pairs and existing contour edges are never suppressed. The
     * check is applied in both directions.
     *
     * @param[in] from_node First vertex.
     * @param[in] to_node Second vertex.
     * @return true when the candidate edge is redundant.
     */
    bool HasSimilarConnectionInDirection(const NavigationNode::SharedPtr& from_node,
                                    const NavigationNode::SharedPtr& to_node);

    /**
     * @brief Activate a decoded or previously inactive vertex when it becomes reachable.
     *
     * A vertex activates when newly observed points cover it. Free navigation
     * vertices also activate when they are near the robot, already connected
     * to odometry, or every neighbor is active.
     *
     * @param[in] node Vertex to activate.
     * @return true when the vertex is active after the call.
     */
    bool ActivateNavigationNode(const NavigationNode::SharedPtr& node);

    /**
     * @brief True if `from_node` already has a shorter similar-heading neighbor than `to_node`.
     *
     * Internavigation pairs only compare against other internavigation
     * neighbors. Covered pairs only compare against other covered neighbors.
     * Contour neighbors and the odometry vertex are skipped.
     *
     * @param[in] from_node Vertex whose existing edges are inspected.
     * @param[in] to_node Candidate neighbor.
     * @return true when a shorter similar-heading edge already exists.
     */
    bool HasShorterConnectionInDirection(const NavigationNode::SharedPtr& from_node, const NavigationNode::SharedPtr& to_node);

    /**
     * @brief Push a position sample and update the filtered vertex position.
     *
     * Free navigation vertices snap to the new sample. Finalized vertices keep
     * their stored position. Other vertices run a RANSAC mean over the
     * position history and keep the previous z after the first sample.
     *
     * @param[in] node Vertex to update.
     * @param[in] new_position Latest observed position.
     * @return true when the position filter has enough inliers to finalize.
     */
    bool UpdateNodePosition(const NavigationNode::SharedPtr& node, const Point3D& new_position);

    /**
     * @brief Reset the position history to a single sample.
     *
     * @param[in] node Vertex to reset.
     * @param[in] new_position Position written into the vertex and history.
     */
    static void InitializeNodePosition(const NavigationNode::SharedPtr& node, const Point3D& new_position);

    /**
     * @brief Push a surface-direction sample and update the filtered directions.
     *
     * Free navigation vertices become pillars. Finalized vertices keep their
     * stored directions. Other vertices run a RANSAC mean; a degenerate mean
     * also marks the vertex as a pillar. A valid mean refreshes convexity.
     *
     * @param[in] node Vertex to update.
     * @param[in] current_directions Latest observed surface-direction pair.
     * @return true when the direction filter has enough inliers to finalize.
     */
    bool UpdateNodeSurfaceDirections(const NavigationNode::SharedPtr& node, std::pair<Point3D, Point3D> current_directions);

    /**
     * @brief Re-evaluate whether a vertex is still a valid contour corner.
     *
     * Boundary vertices always survive. Internavigation vertices fail only
     * when they sit in occupied terrain inside the surrounding stack.
     * Unmatched vertices fail inside the margin range or near new points.
     * Matched unfinished vertices update position and direction filters.
     *
     * @param[in] node Vertex to re-evaluate.
     * @return false when the vertex should be cleared as a false positive.
     */
    bool ReevaluateCorner(const NavigationNode::SharedPtr node);

    /**
     * @brief Append a successful contour vote for the vertex pair.
     *
     * Creates both vote queues and potential-contour links on the first vote.
     * Later votes append 1 and trim the queues to VotesSize().
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    void RecordContourVote(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node);

    /**
     * @brief Append a failed contour vote for the vertex pair.
     *
     * Does nothing if the pair has never been voted.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    void DeleteContourVote(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node);

    /**
     * @brief Keep the two highest-voted contour edges of a vertex.
     *
     * Successful contour votes are ranked by sum. The top two pairs receive
     * both a contour edge and a visibility edge. Lower-ranked contour edges
     * are removed, and the visibility edge is dropped when no polygon edge
     * remains.
     *
     * @param[in] node Vertex whose contour neighbors are ranked.
     */
    void ConnectTopTwoContours(const NavigationNode::SharedPtr& node);

    /**
     * @brief True if nearby internavigation vertices cover the query vertex.
     *
     * Free navigation vertices and already covered vertices return true. A
     * vertex is covered when the robot or a nearby internavigation waypoint
     * is within match_distance, or when a voted visibility edge observes it
     * from a covering surface direction. Pillar vertices skip the direction
     * test.
     *
     * @param[in] node Vertex to test.
     * @return true when the surrounding terrain of @p node has been observed.
     */
    bool IsNodeFullyCovered(const NavigationNode::SharedPtr& node);

    /**
     * @brief True if the local terrain planner finds a path between the vertices.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when TerrainPlanner reports a traversable local path.
     */
    bool ReevaluateConnectionUsingTerrain(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr right_node);


    /**
     * @brief True if a dynamic environment occupies the vertex terrain cell.
     *
     * Static environments always return false. Dynamic environments query
     * TerrainPlanner::IsPointOccupied().
     *
     * @param[in] node Vertex to test.
     * @return true when the vertex should be treated as occupied.
     */
    inline bool IsNodeInTerrainOccupied(const NavigationNode::SharedPtr& node) {
        if (!PlannerContext::Active().is_static_environment && terrain_planner_.IsPointOccupied(node->position)) return true;
        return false;
    }

    /**
     * @brief Assign the next unique id and index the vertex.
     *
     * Writes node->id, inserts the vertex into node_index_map_, and advances
     * id_tracker_.
     *
     * @param[in] node Vertex that has not yet received an id.
     */
    static inline void AssignGlobalNodeId(const NavigationNode::SharedPtr& node) {
        node->id = id_tracker_;
        node_index_map_.insert({node->id, node});
        id_tracker_ ++;
    }

    /**
     * @brief Remove a vertex from the id lookup map.
     *
     * @param[in] node Vertex whose id should no longer resolve.
     */
    static inline void RemoveNodeIdFromMap(const NavigationNode::SharedPtr& node) {
        node_index_map_.erase(node->id);
    }

    /**
     * @brief Switch the current internavigation waypoint and grow a trajectory edge.
     *
     * The first waypoint only initializes last_navigation_node_. A later
     * switch recenters TerrainPlanner and inserts a trajectory edge between
     * the previous and current waypoints.
     *
     * @param[in] navigation_node Candidate internavigation waypoint. Null or
     *            non-waypoint vertices are ignored.
     */
    inline void UpdateCurrentNavigationNode(const NavigationNode::SharedPtr& navigation_node) {
        if (navigation_node == nullptr || !navigation_node->is_navigation_point) return;
        current_navigation_node_ = navigation_node;
        if (last_navigation_node_ == nullptr) {
            terrain_planner_.UpdateCenterNode(current_navigation_node_);
            last_navigation_node_ = current_navigation_node_;
        } else if (last_navigation_node_ != current_navigation_node_) {
            terrain_planner_.UpdateCenterNode(current_navigation_node_);
            this->AddTrajectoryConnection(current_navigation_node_, last_navigation_node_);
            last_navigation_node_ = current_navigation_node_;
        }
    }

    /**
     * @brief Insert an undirected trajectory edge between two waypoints.
     *
     * Creates a zero miss counter on both vertices. Existing trajectory edges
     * are left unchanged. Null endpoints are ignored.
     *
     * @param[in] current_node Newly selected internavigation waypoint.
     * @param[in] last_node Previous internavigation waypoint.
     */
    inline void AddTrajectoryConnection(const NavigationNode::SharedPtr& current_node, const NavigationNode::SharedPtr& last_node) {
        if (last_node == nullptr || current_node == nullptr) return;
        if (!NodeQuery::IsTypeInStack(last_node, current_node->trajectory_connections) &&
            !NodeQuery::IsTypeInStack(current_node, last_node->trajectory_connections))
        {
            current_node->trajectory_votes.insert({last_node->id, 0});
            last_node->trajectory_votes.insert({current_node->id, 0});
            current_node->trajectory_connections.push_back(last_node);
            last_node->trajectory_connections.push_back(current_node);
        }
    }

    /**
     * @brief Decrement the trajectory miss counter after a successful terrain path.
     *
     * The counter stops at zero. Both vertices store the same counter.
     *
     * @param[in] left_node First waypoint.
     * @param[in] right_node Second waypoint.
     */
    inline void RecordValidTrajectoryEdge(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        const auto it1 = left_node->trajectory_votes.find(right_node->id);
        const auto it2 = right_node->trajectory_votes.find(left_node->id);

        if (it1->second > 0) {
            --it1->second;
            --it2->second;
        }
    }

    /**
     * @brief Increment the trajectory miss counter and drop the edge when it expires.
     *
     * After FinalizeThreshold() consecutive misses the trajectory votes and
     * undirected links are erased from both vertices.
     *
     * @param[in] left_node First waypoint.
     * @param[in] right_node Second waypoint.
     */
    inline void RemoveInvalidTrajectoryEdge(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        const auto it1 = left_node->trajectory_votes.find(right_node->id);
        const auto it2 = right_node->trajectory_votes.find(left_node->id);
        if (PlannerContext::Active().is_debug) {
            if (it1 == left_node->trajectory_votes.end() || it2 == right_node->trajectory_votes.end() || it1->second != it2->second) {
                AERROR << "DG: Trajectory votes queue error.";
                return;
            }
        }
        ++it1->second;
        ++it2->second;
        if (int(it1->second) > graph_params_.FinalizeThreshold()) {
            if (PlannerContext::Active().is_debug) AERROR << "DG: Current trajectory edge disconnected, no traversable path found.";
            left_node->trajectory_votes.erase(right_node->id);
            NodeQuery::EraseNodeFromStack(right_node, left_node->trajectory_connections);

            right_node->trajectory_votes.erase(left_node->id);
            NodeQuery::EraseNodeFromStack(left_node, right_node->trajectory_connections);

        }
    }

    /**
     * @brief Increment the miss counter and mark the vertex merged when it expires.
     *
     * Static vertices are never cleared. Internavigation waypoints use twice
     * ClearCounterThreshold() before they are marked merged.
     *
     * @param[in] node Vertex that failed ReevaluateCorner().
     * @return true when the vertex should be removed from the graph.
     */
    inline bool SetNodeToClear(const NavigationNode::SharedPtr& node) {
        if (node->IsStaticNode()) return false;
        node->clear_counter ++;
        const int clear_limit = node->is_navigation_point
                                    ? graph_params_.ClearCounterThreshold() * 2
                                    : graph_params_.ClearCounterThreshold();
        if (node->clear_counter > clear_limit) {
            node->is_merged = true;
            return true;
        }
        return false;
    }

    /**
     * @brief Promote contour-matched margin vertices into the near stacks.
     *
     * A margin vertex that regained a contour match is marked near and
     * wide-near, then appended to both stacks.
     *
     * @param[in] margin_nodes Vertices between the near and extended ranges.
     * @param[in,out] near_nodes Near stack that receives matched vertices.
     * @param[in,out] wide_nodes Wide-near stack that receives matched vertices.
     */
    inline void UpdateNearNodesWithMatchedMarginNodes(const std::vector<NavigationNode::SharedPtr>& margin_nodes, std::vector<NavigationNode::SharedPtr>& near_nodes, std::vector<NavigationNode::SharedPtr>& wide_nodes) {
        for (const auto& node : margin_nodes) {
            if (node->is_contour_match) {
                node->is_widely_near = true;
                wide_nodes.push_back(node);
                node->is_near_node = true;
                near_nodes.push_back(node);
            }
        }
    }

    /**
     * @brief Decrement the miss counter after a successful corner re-evaluation.
     *
     * Static vertices are left unchanged. The counter stops at zero.
     *
     * @param[in] node Vertex that passed ReevaluateCorner().
     */
    inline void ReduceClearCounter(const NavigationNode::SharedPtr& node) {
        if (node->IsStaticNode()) return;
        node->clear_counter --;
        if (node->clear_counter < 0) {
            node->clear_counter = 0;
        }
    }

    /**
     * @brief True if an internavigation waypoint is still usable by the robot.
     *
     * The waypoint must exist, lie within local_plan_range of the estimated
     * total score, and share the robot floor band within margin_height.
     *
     * @param[in] navigation_node Candidate internavigation waypoint.
     * @return true when the waypoint can remain current.
     */
    inline bool IsNavigationPointInRange(const NavigationNode::SharedPtr& navigation_node) {
        return navigation_node != nullptr &&
               navigation_node->estimated_total_score <= PlannerContext::Active().local_plan_range &&
               NodeQuery::IsPointInToleratedHeight(navigation_node->position,
                                                   PlannerContext::Active().margin_height);
    }

    /**
     * @brief True if both vertices may still receive a polygon vote.
     *
     * A finalized vertex that is neither contour-matched nor a free
     * navigation vertex cannot form a new polygon connection.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when a polygon vote is allowed.
     */
    inline bool IsPolygonMatchedForConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        if ((left_node->is_finalized && !left_node->is_contour_match && !left_node->IsFreeNavigationNode()) ||
            (right_node->is_finalized && !right_node->is_contour_match && !right_node->IsFreeNavigationNode()))
        {
            return false;
        }
        return true;
    }

    /**
     * @brief True if the polygon vote queue currently accepts the edge.
     *
     * Both vertices must hold a vote queue. The left queue must succeed, and
     * the pair must be a direct connection or already hold more than two
     * votes.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when the polygon edge is accepted.
     */
    inline bool IsPolygonEdgeVoteTrue(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        const auto it1 = left_node->edge_votes.find(right_node->id);
        const auto it2 = right_node->edge_votes.find(left_node->id);
        if (it1 != left_node->edge_votes.end() && it2 != right_node->edge_votes.end()) {
            if (NodeQuery::IsVoteTrue(it1->second)) {
                if (PlannerContext::Active().is_debug && !NodeQuery::IsVoteTrue(it2->second)) AERROR << "DG: Polygon edge vote result are not matched.";
                if (IsNodeDirectConnection(left_node, right_node) || it1->second.size() > 2) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * @brief True if the pair may accept a polygon vote without extra history.
     *
     * Free navigation vertices and contour-matched vertices form a direct
     * connection. Other pairs need more than two polygon votes.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when the pair is a direct connection.
     */
    inline bool IsNodeDirectConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        return left_node->IsFreeNavigationNode() || right_node->IsFreeNavigationNode() ||
               left_node->is_contour_match || right_node->is_contour_match;
    }

    /**
     * @brief Keep an out-of-range contour vertex alive for FinalizeThreshold() cycles.
     *
     * An existing entry has its remaining lifetime refreshed. A new entry
     * starts with an empty set of reached neighbors.
     *
     * @param[in] node Contour vertex that left the near range.
     */
    inline void AddNodeToOutOfRangeContourMap(const NavigationNode::SharedPtr& node) {
        const auto it = out_of_range_contour_map_.find(node);
        if (it != out_of_range_contour_map_.end()) it->second.first = graph_params_.FinalizeThreshold();
        else {
            std::unordered_set<NavigationNode::SharedPtr> empty_set;
            const auto init_pair = std::make_pair(graph_params_.FinalizeThreshold(), empty_set);
            out_of_range_contour_map_.insert({node, init_pair});
        }
    }

    /**
     * @brief Create a contour-matched navigation vertex.
     *
     * Allocates a vertex at the contour position, copies the contour pointer,
     * free-space label, and surface directions, then seeds the direction
     * filter.
     *
     * @param[in] contour_node Matched contour corner.
     * @param[out] node Created navigation vertex.
     */
    inline void CreateNavigationNodeFromContour(const ContourNode::SharedPtr& contour_node, NavigationNode::SharedPtr& node) {
        CreateNavigationNodeFromPoint(contour_node->position, node, false);
        node->is_contour_match = true;
        node->contour_node = contour_node;
        node->free_direction = contour_node->free_direction;
        UpdateNodeSurfaceDirections(node, contour_node->surface_directions);
    }

    /**
     * @brief True if both vertices are boundary vertices already linked by a contour edge.
     *
     * Boundary pairs skip the usual contour-direction and terrain votes.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true when the pair is an existing boundary contour edge.
     */
    inline bool IsBoundaryConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        return left_node->is_boundary && right_node->is_boundary &&
               NodeQuery::IsTypeInStack(right_node, left_node->contour_connections);
    }

    /**
     * @brief True if a contour corner should become a new navigation vertex.
     *
     * The corner must be contour-necessary or near newly observed points, sit
     * on a terrain neighbor, and lie on the terrain surface. A necessary
     * corner that fails the terrain test loses the necessary flag.
     *
     * @param[in] contour_node Candidate contour corner.
     * @param[out] is_near_new_points True when newly observed points cover the
     *             corner. Used later to decide whether the new vertex may be
     *             a frontier.
     * @return true when ExtractGraphNodes() should create a vertex.
     */
    inline bool IsValidNewNode(const ContourNode::SharedPtr contour_node, bool& is_near_new_points) {
        is_near_new_points = CloudOperations::IsPointNearNewPoints(contour_node->position, true);
        if (contour_node->is_contour_necessary || is_near_new_points) {
            if (MapHandler::IsNavPointOnTerrainNeighbor(contour_node->position, false) && IsPointOnTerrain(contour_node->position)) {
                return true;
            } else if (contour_node->is_contour_necessary) {
                contour_node->is_contour_necessary = false;
            }
        }
        return false;
    }

    /**
     * @brief Add an undirected contour edge if it is not already present.
     *
     * Also inserts the pair into ContourGraph contour sets.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     */
    static inline void AddContourConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        if (!NodeQuery::IsTypeInStack(left_node, right_node->contour_connections) &&
            !NodeQuery::IsTypeInStack(right_node, left_node->contour_connections))
        {
            left_node->contour_connections.push_back(right_node);
            right_node->contour_connections.push_back(left_node);
            ContourGraph::AddContourToSets(left_node, right_node);
        }
    }

    /**
     * @brief Erase the undirected contour edge between two vertices.
     *
     * @param[in] left_node First vertex.
     * @param[in] right_node Second vertex.
     * @return true if a contour edge was present and removed.
     */
    static inline bool DeleteContourConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
        if (!NodeQuery::IsTypeInStack(left_node, right_node->contour_connections)) return false;

        NodeQuery::EraseNodeFromStack(right_node, left_node->contour_connections);
        NodeQuery::EraseNodeFromStack(left_node, right_node->contour_connections);
        ContourGraph::DeleteContourFromSets(left_node, right_node);
        return true;
    }

    /**
     * @brief Drop every trajectory edge of a vertex.
     *
     * Removes the reverse links and vote counters on neighboring waypoints.
     *
     * @param[in] node Vertex whose trajectory edges should be removed.
     */
    static inline void ClearTrajectoryConnections(const NavigationNode::SharedPtr& node) {
        for (const auto& trajectory_node : node->trajectory_connections) {
            trajectory_node->trajectory_votes.erase(node->id);
            NodeQuery::EraseNodeFromStack(node, trajectory_node->trajectory_connections);
        }
        node->trajectory_connections.clear();
        node->trajectory_votes.clear();
    }

    /**
     * @brief Reset failed contour votes among the remaining neighbors of a vertex.
     *
     * When a vertex is removed, pairs of its contour neighbors whose vote
     * currently fails are collapsed to a single failed vote so they can be
     * retested later.
     *
     * @param[in] node Vertex about to lose its contour edges.
     */
    static inline void ResetBlockedContourPairs(const NavigationNode::SharedPtr& node) {
        if (node->contour_connections.empty()) return;
        const std::size_t N = node->contour_connections.size();
        for (std::size_t i=0; i<N; i++) {
            for (std::size_t j=0; j<N; j++) {
                if (i == j || j > i) continue;
                const NavigationNode::SharedPtr first_contour_node = node->contour_connections[i];
                const NavigationNode::SharedPtr second_contour_node = node->contour_connections[j];
                const auto it1 = first_contour_node->contour_votes.find(second_contour_node->id);
                if (it1 != first_contour_node->contour_votes.end()) {
                    if (!NodeQuery::IsVoteTrue(it1->second, false)) {
                        const auto it2 = second_contour_node->contour_votes.find(first_contour_node->id);
                        it1->second.assign(1, 0);
                        it2->second.assign(1, 0);
                    }
                }
            }
        }
    }

    /**
     * @brief Drop every contour edge and potential contour of a vertex.
     *
     * Failed neighbor pairs are reset first. Active out-of-range neighbors
     * that still hold a successful contour vote are inserted into the
     * out-of-range map so they can reconnect later.
     *
     * @param[in] node Vertex whose contour state should be removed.
     */
    inline void ClearContourConnections(const NavigationNode::SharedPtr& node) {
        ResetBlockedContourPairs(node);
        for (const auto& contour_connected_node : node->contour_connections) {
            NodeQuery::EraseNodeFromStack(node, contour_connected_node->contour_connections);
            ContourGraph::DeleteContourFromSets(contour_connected_node, node);
        }
        for (const auto& potential_node : node->potential_contours) {
            const auto it = potential_node->contour_votes.find(node->id);
            if (potential_node->is_active && !potential_node->is_near_node && NodeQuery::IsVoteTrue(it->second, false)) {
                AddNodeToOutOfRangeContourMap(potential_node);
            }
            NodeQuery::EraseNodeFromStack(node, potential_node->potential_contours);
            potential_node->contour_votes.erase(it);
        }
        node->contour_connections.clear();
        node->contour_votes.clear();
        node->potential_contours.clear();
    }

    /**
     * @brief True if the vertex is marked merged and may be removed.
     *
     * Static vertices have is_merged cleared and always return false.
     *
     * @param[in] node Vertex to test.
     * @return true when ClearMergedNodes() should drop the vertex.
     */
    static inline bool IsMergedNode(const NavigationNode::SharedPtr& node) {
        if (node->IsStaticNode()) {
            node->is_merged = false;
            return false;
        }
        return node->is_merged;
    }

    /**
     * @brief Clear finalized state and both filter histories.
     *
     * Used when nearby environment changes force a contour corner to be
     * re-filtered.
     *
     * @param[in] node Vertex whose filters should restart.
     */
    inline void ResetNodeFilters(const NavigationNode::SharedPtr& node) {
        node->is_finalized = false;
        node->position_history.clear();
        node->surface_direction_history.clear();
    }

    /**
     * @brief Collapse contour vote queues to the current vote result.
     *
     * A successful queue becomes a single 1. A failed queue becomes a single 0.
     * Both endpoints are updated together.
     *
     * @param[in] node Vertex whose contour votes should be reset.
     */
    inline void ResetContourVotes(const NavigationNode::SharedPtr& node) {
        for (const auto& potential_node : node->potential_contours) {
            const auto it1 = node->contour_votes.find(potential_node->id);
            const auto it2 = potential_node->contour_votes.find(node->id);
            if (NodeQuery::IsVoteTrue(it1->second, false)) {
                it1->second.assign(1, 1);
                it2->second.assign(1, 1);
            } else {
                it1->second.assign(1, 0);
                it2->second.assign(1, 0);
            }
        }
    }

    /**
     * @brief Collapse polygon vote queues to the current vote result.
     *
     * A successful queue becomes a single 1. A failed queue becomes a single 0.
     * Both endpoints are updated together.
     *
     * @param[in] node Vertex whose polygon votes should be reset.
     */
    inline void ResetPolygonVotes(const NavigationNode::SharedPtr& node) {
        for (const auto& potential_node : node->potential_edges) {
            const auto it1 = node->edge_votes.find(potential_node->id);
            const auto it2 = potential_node->edge_votes.find(node->id);
            if (NodeQuery::IsVoteTrue(it1->second)) {
                it1->second.assign(1, 1);
                it2->second.assign(1, 1);
            } else {
                it1->second.assign(1, 0);
                it2->second.assign(1, 0);
            }
        }
    }

    /**
     * @brief Reset both contour and polygon vote queues of a vertex.
     *
     * @param[in] node Vertex whose connection votes should be reset.
     */
    inline void ResetNodeConnectVotes(const NavigationNode::SharedPtr& node) {
        ResetContourVotes(node);
        ResetPolygonVotes(node);
    }

    /**
     * @brief Remove a vertex from the near, wide, margin, and internavigation stacks.
     *
     * Internavigation waypoints are also dropped from nearby_navigation_nodes_
     * and surrounding_navigation_nodes_.
     *
     * @param[in] node Vertex being removed from the graph.
     */
    inline void ClearNodeFromInternalStacks(const NavigationNode::SharedPtr& node) {
        NodeQuery::EraseNodeFromStack(node, near_navigation_nodes_);
        NodeQuery::EraseNodeFromStack(node, wide_near_nodes_);
        NodeQuery::EraseNodeFromStack(node, margin_near_nodes_);
        if (node->is_navigation_point) {
            NodeQuery::EraseNodeFromStack(node, nearby_navigation_nodes_);
            NodeQuery::EraseNodeFromStack(node, surrounding_navigation_nodes_);
        }
    }

    /**
     * @brief Drop merged vertices and expire out-of-range contour entries.
     *
     * Each merged vertex loses its visibility, contour, and trajectory edges,
     * then leaves the id map and internal stacks. Out-of-range contour
     * entries lose one lifetime tick and are dropped when they expire, return
     * to the near range, or become merged. Survivors are copied into
     * out_contour_nodes_.
     */
    inline void ClearMergedNodes() {
        global_graph_nodes_.erase(
            std::remove_if(global_graph_nodes_.begin(), global_graph_nodes_.end(),
                           [this](const NavigationNode::SharedPtr& node) {
                               if (!IsMergedNode(node)) {
                                   return false;
                               }
                               ClearNodeConnections(node);
                               ClearContourConnections(node);
                               ClearTrajectoryConnections(node);
                               RemoveNodeIdFromMap(node);
                               ClearNodeFromInternalStacks(node);
                               return true;
                           }),
            global_graph_nodes_.end());

        out_contour_nodes_.clear();
        out_contour_nodes_.reserve(out_of_range_contour_map_.size());
        for (auto it = out_of_range_contour_map_.begin(); it != out_of_range_contour_map_.end();) {
            --it->second.first;
            if (it->second.first <= 0 || it->first->is_near_node || IsMergedNode(it->first)) {
                it = out_of_range_contour_map_.erase(it);
            } else {
                out_contour_nodes_.push_back(it->first);
                ++it;
            }
        }
    }

};


}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_DYNAMIC_GRAPH_HPP_
