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
 * @file dynamic_graph.cpp
 * @brief Dynamic visibility graph that grows, votes, and prunes FAR vertices
 *        (implementation).
 */

#include "autonomy/planning/planner/far_planner/graph/dynamic_graph.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>

#include "autonomy/common/logging.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

ParameterHandler DynamicGraph::graph_params_;
std::vector<NavigationNode::SharedPtr> DynamicGraph::global_graph_nodes_;
std::size_t DynamicGraph::id_tracker_;
std::unordered_map<std::size_t, NavigationNode::SharedPtr> DynamicGraph::node_index_map_;
std::unordered_map<NavigationNode::SharedPtr,
                   std::pair<int, std::unordered_set<NavigationNode::SharedPtr>>>
    DynamicGraph::out_of_range_contour_map_;

void DynamicGraph::Initialize(const ParameterHandler& params) {
    graph_params_ = params;
    connect_angle_cosine_ = std::cos(graph_params_.ConnectAngleThreshold());
    noise_angle_cosine_ = std::cos(PlannerContext::Active().angle_noise);
    id_tracker_     = 1;
    last_connection_position_ = Point3D(0,0,0);
    terrain_params_.SetWorldFrame(PlannerContext::Active().world_frame_id);
    terrain_params_.SetVoxelSize(PlannerContext::Active().leaf_size);
    terrain_params_.SetRadius(PlannerContext::Active().near_distance * 2.0f);
    terrain_params_.SetInflateSize(PlannerContext::Active().obstacle_inflate);
    terrain_planner_.Initialize(terrain_params_);
}

void DynamicGraph::UpdateRobotPosition(const Point3D& robot_position) {
    robot_position_ = robot_position;
    terrain_planner_.SetLocalTerrainObstacleCloud(PlannerContext::Active().local_terrain_obstacle_);
    if (odometry_node_ == nullptr) {
        this->CreateNavigationNodeFromPoint(robot_position_, odometry_node_, true);
        this->AddNodeToGraph(odometry_node_);
        if (PlannerContext::Active().is_debug) AINFO << "DG: Odom node has been initilaized.";
    } else {
        this->UpdateNodePosition(odometry_node_, robot_position_);
    }
    PlannerContext::Active().odometry_position = odometry_node_->position;
    terrain_planner_.VisualPaths();
}

bool DynamicGraph::NeedsNavigationPoint() {
    if (current_navigation_node_ == nullptr ) { // create nearest nav point
        last_connection_position_ = PlannerContext::Active().free_odometry_position;
        return true;
    }
    const auto it = odometry_node_->edge_votes.find(current_navigation_node_->id);
    if (is_bridge_navigation_ || it == odometry_node_->edge_votes.end() || !this->IsNavigationPointInRange(current_navigation_node_)) {
        float minimum_distance_squared = PlannerContext::Active().kInfinity;
        for (const auto& navigation_point : nearby_navigation_nodes_) {
            const float current_distance_squared =
                (navigation_point->position - last_connection_position_).SquaredNorm();
            if (current_distance_squared < minimum_distance_squared) {
                minimum_distance_squared = current_distance_squared;
            }
        }
        const float clearance = PlannerContext::Active().navigation_clearance_distance;
        if (minimum_distance_squared > clearance * clearance &&
            minimum_distance_squared < PlannerContext::Active().kInfinity) {
            return true;
        }
    }
    const float near_distance = PlannerContext::Active().near_distance;
    if ((PlannerContext::Active().free_odometry_position - last_connection_position_).SquaredNorm() >
            near_distance * near_distance || 
        (it != odometry_node_->edge_votes.end() && it->second.back() == 1)) 
    {
        last_connection_position_ = PlannerContext::Active().free_odometry_position;
    }
    return false;
}

bool DynamicGraph::ExtractGraphNodes(const std::vector<ContourNode::SharedPtr>& new_contour_nodes) {
    if (new_contour_nodes.empty()) return false;
    NavigationNode::SharedPtr new_node = nullptr;
    new_nodes_.clear();
    if (this->NeedsNavigationPoint()) { // check wheter or not need inter navigation points
        if (PlannerContext::Active().is_debug) AINFO << "DG: One trajectory node has been created.";
        this->CreateNavigationNodeFromPoint(last_connection_position_, new_node, false, true);
        new_nodes_.push_back(new_node);
        last_connection_position_ = PlannerContext::Active().free_odometry_position;
        if (is_bridge_navigation_) is_bridge_navigation_ = false;
    }
    for (const auto& contour_node : new_contour_nodes) {
        bool is_near_new_points = false;
        if (this->IsValidNewNode(contour_node, is_near_new_points)) {
            this->CreateNavigationNodeFromContour(contour_node, new_node);
            if (!is_near_new_points) {
                new_node->is_block_frontier = true;
            }
            new_nodes_.push_back(new_node);
        }
    }
    if (new_nodes_.empty()) return false;
    else return true;
}

void DynamicGraph::SetVisibilityConnection(const NavigationNode::SharedPtr& left_node,
                                          const NavigationNode::SharedPtr& right_node,
                                          bool is_connected) {
    if (is_connected) {
        AddPolygonEdge(left_node, right_node);
        AddEdge(left_node, right_node);
        return;
    }
    ErasePolygonEdge(left_node, right_node);
    EraseEdge(left_node, right_node);
}

void DynamicGraph::UpdateNavigationGraph(const std::vector<NavigationNode::SharedPtr>& new_nodes,
                                  bool is_freeze_graph,
                                  std::vector<NavigationNode::SharedPtr>& clear_nodes)
{
    // clear false positive node detection
    clear_nodes.clear();
    if (!is_freeze_graph) {
        for (const auto& node : extended_match_nodes_) {
            if (node->IsStaticNode() || node == current_navigation_node_) continue;
            if (!this->ReevaluateCorner(node)) {
                if (this->SetNodeToClear(node)) {
                    clear_nodes.push_back(node);
                }
            } else {
                this->ReduceClearCounter(node);
            }
        }
        // re-evaluate trajectory edge using terrain planner
        if (!PlannerContext::Active().is_static_environment && current_navigation_node_ != nullptr) {
            std::vector<NavigationNode::SharedPtr> navigation_check_nodes = surrounding_navigation_nodes_;
            if (!NodeQuery::IsTypeInStack(current_navigation_node_, navigation_check_nodes)) {
                navigation_check_nodes.push_back(current_navigation_node_);
            }
            for (const auto& surrounding_navigation_node : navigation_check_nodes) {
                const std::vector<NavigationNode::SharedPtr> trajectory_connections = surrounding_navigation_node->trajectory_connections;
                for (const auto& trajectory_node : trajectory_connections) {
                if (this->ReevaluateConnectionUsingTerrain(surrounding_navigation_node, trajectory_node)) {
                        this->RecordValidTrajectoryEdge(surrounding_navigation_node, trajectory_node);
                    } else {
                        this->RemoveInvalidTrajectoryEdge(surrounding_navigation_node, trajectory_node);
                    }
                }   
            }     
        }
    }
    // clear merged nodes in stacks
    this->ClearMergedNodes();
    // add matched margin nodes into near and wide near nodes
    this->UpdateNearNodesWithMatchedMarginNodes(margin_near_nodes_, near_navigation_nodes_, wide_near_nodes_);
    // check-add connections to odom node with wider near nodes
    std::vector<NavigationNode::SharedPtr> codom_check_list = wide_near_nodes_;
    codom_check_list.insert(codom_check_list.end(), new_nodes.begin(), new_nodes.end()); // add new nodes to check list
    for (const auto& check_node : codom_check_list) {
        if (check_node->is_odometry) continue;
        SetVisibilityConnection(odometry_node_, check_node,
                                IsValidConnection(odometry_node_, check_node, false));
    }
    if (!is_freeze_graph) {
        // Adding new nodes to near nodes stack
        for (const auto& new_node : new_nodes) {
            this->AddNodeToGraph(new_node);
            new_node->is_near_node = true;
            near_navigation_nodes_.push_back(new_node);
            if (new_node->is_navigation_point) this->UpdateCurrentNavigationNode(new_node);
            if (new_node->contour_node != nullptr) {
                ContourGraph::MatchContourNodeWithNavigationNode(new_node->contour_node, new_node);
            }
        }
        // connect outrange contour nodes
        for (const auto& out_of_range_node : out_contour_nodes_) {
            const NavigationNode::SharedPtr matched_node = ContourGraph::MatchOutOfRangeNodeWithContourNode(out_of_range_node, near_navigation_nodes_);
            const auto it = out_of_range_contour_map_.find(out_of_range_node);
            if (matched_node != nullptr) {
                this->RecordContourVote(out_of_range_node, matched_node);
                it->second.second.insert(matched_node);

            }
            for (const auto& reached_node : it->second.second) {
                if (reached_node != matched_node) {
                    this->DeleteContourVote(out_of_range_node, reached_node);
                }
            }
        }
        // reconnect between near nodes
        std::vector<NavigationNode::SharedPtr> outside_break_nodes;
        for (std::size_t i=0; i<near_navigation_nodes_.size(); i++) {
            const NavigationNode::SharedPtr left_navigation_node = near_navigation_nodes_[i];
            if (left_navigation_node->is_odometry) continue;
            // re-evaluate nodes which are not in near
            const std::vector<NavigationNode::SharedPtr> connected_nodes_copy = left_navigation_node->connected_nodes;
            for (const auto& connected_node : connected_nodes_copy) {
                if (connected_node->is_odometry || connected_node->is_near_node || connected_node->IsOutsideGoal() || NodeQuery::IsTypeInStack(connected_node, left_navigation_node->contour_connections)) continue;
                const bool is_connected =
                    IsValidConnection(left_navigation_node, connected_node, false);
                SetVisibilityConnection(left_navigation_node, connected_node, is_connected);
                if (!is_connected) {
                    outside_break_nodes.push_back(connected_node);
                } 
            }
            for (std::size_t j=0; j<near_navigation_nodes_.size(); j++) {
                const NavigationNode::SharedPtr right_navigation_node = near_navigation_nodes_[j];
                if (i == j || j > i || right_navigation_node->is_odometry) continue;
                SetVisibilityConnection(
                    left_navigation_node, right_navigation_node,
                    IsValidConnection(left_navigation_node, right_navigation_node, true));
            }
            for (const auto& out_of_range_contour_node : out_contour_nodes_) {
                if (!out_of_range_contour_node->is_contour_match || !left_navigation_node->is_contour_match) continue;
                if (ContourGraph::IsNavigationNodesConnectFromContour(left_navigation_node, out_of_range_contour_node)) {
                    this->RecordContourVote(left_navigation_node, out_of_range_contour_node);
                } else {
                    this->DeleteContourVote(left_navigation_node, out_of_range_contour_node);
                }
            }
            this->ConnectTopTwoContours(left_navigation_node);
        }
        // update out range break nodes connects
        for (const auto& node : near_navigation_nodes_) {
            for (const auto& outside_break_node : outside_break_nodes) {
                SetVisibilityConnection(node, outside_break_node,
                                        IsValidConnection(node, outside_break_node, false));
            }
        }
        // Analysisig frontier nodes
        for (const auto& node : near_navigation_nodes_) {
            node->is_covered = IsNodeFullyCovered(node);
            node->is_frontier = IsFrontierNode(node);
        }
    }
}

bool DynamicGraph::IsValidConnection(const NavigationNode::SharedPtr& left_node, 
                                  const NavigationNode::SharedPtr& right_node,
                                  bool is_check_contour) 
{
    const float distance_squared = (left_node->position - right_node->position).SquaredNorm();
    const float epsilon = PlannerContext::Active().kEpsilon;
    if (distance_squared < epsilon * epsilon) return true;
    if ((left_node->is_odometry || right_node->is_odometry) && (left_node->is_navigation_point || right_node->is_navigation_point)) {
        const float clearance = PlannerContext::Active().navigation_clearance_distance;
        if (distance_squared < clearance * clearance) return true;
    } 
    if (is_check_contour) {
        if (this->IsBoundaryConnection(left_node, right_node) || (ContourGraph::IsNavigationNodesConnectFromContour(left_node, right_node) && IsOnTerrainConnection(left_node, right_node, true))) {
            this->RecordContourVote(left_node, right_node);
        } else if (left_node->is_contour_match && right_node->is_contour_match) {
            this->DeleteContourVote(left_node, right_node);
        }
    }
    bool is_connected = false;
    const int vote_queue_size = (left_node->is_odometry || right_node->is_odometry) ? std::ceil(graph_params_.VotesSize() / 3.0f) : graph_params_.VotesSize();
    if (IsConvexConnection(left_node, right_node) && this->IsInDirectConstraint(left_node, right_node) && ContourGraph::IsNavigationNodesConnectFreePolygon(left_node, right_node) && IsOnTerrainConnection(left_node, right_node, false)) {
        if (this->IsPolygonMatchedForConnection(left_node, right_node)) {
            RecordPolygonVote(left_node, right_node, vote_queue_size);
        }
    } else {
        DeletePolygonVote(left_node, right_node, vote_queue_size);
    }
    if (this->IsPolygonEdgeVoteTrue(left_node, right_node)) {
        if (!this->HasSimilarConnectionInDirection(left_node, right_node)) is_connected = true;
    } else if (left_node->is_odometry || right_node->is_odometry) {
        left_node->edge_votes.erase(right_node->id);
        right_node->edge_votes.erase(left_node->id);
        // clear potential connections
        NodeQuery::EraseNodeFromStack(right_node, left_node->potential_edges);
        NodeQuery::EraseNodeFromStack(left_node, right_node->potential_edges);
    }
    if (!is_connected) {
        if (NodeQuery::IsTypeInStack(left_node, right_node->trajectory_connections)) is_connected = true;
        if ((left_node->is_odometry || right_node->is_odometry) && current_navigation_node_ != nullptr) {
            if (left_node->is_odometry && NodeQuery::IsTypeInStack(right_node, current_navigation_node_->trajectory_connections)) {
                if (Geometry::IsInCylinder(current_navigation_node_->position, right_node->position, left_node->position, PlannerContext::Active().near_distance)) {
                    is_connected = true;
                }   
            } else if (right_node->is_odometry && NodeQuery::IsTypeInStack(left_node, current_navigation_node_->trajectory_connections)) {
                if (Geometry::IsInCylinder(current_navigation_node_->position, left_node->position, right_node->position, PlannerContext::Active().near_distance)) {
                    is_connected = true;
                }
            }
        }
    }
    // Tight contour gaps around the robot can still admit an odometry edge.
    if (!is_connected && (left_node->is_odometry || right_node->is_odometry) && IsConvexConnection(left_node, right_node) && this->IsInDirectConstraint(left_node, right_node)) {
        if (left_node->is_odometry && !right_node->contour_connections.empty()) {
            for (const auto& contour_node : right_node->contour_connections) {
                if (Geometry::IsInCylinder(contour_node->position, right_node->position, left_node->position, PlannerContext::Active().navigation_clearance_distance)) {
                    is_connected = true;
                }
            }
        } else if (right_node->is_odometry && !left_node->contour_connections.empty()) {
            for (const auto& contour_node : left_node->contour_connections) {
                if (Geometry::IsInCylinder(contour_node->position, left_node->position, right_node->position, PlannerContext::Active().navigation_clearance_distance)) {
                    is_connected = true;
                }
            }
        }
    }
    return is_connected;
}

bool DynamicGraph::IsOnTerrainConnection(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node, bool is_contour) {
        if (!left_node->is_active || !right_node->is_active) return true;
        Point3D mid_point = (left_node->position + right_node->position) / 2.0f;
        const Point3D difference = right_node->position - left_node->position;
        const float match_distance = PlannerContext::Active().match_distance;
        if (difference.SquaredNorm() > match_distance * match_distance &&
            difference.z() * difference.z() > difference.SquaredPlanarNorm()) {
            if (!is_contour) {
            RemoveInvalidTerrainConnection(left_node, right_node);
        }
        return false;
        } 
        if (is_contour && left_node->contour_votes.find(right_node->id) != left_node->contour_votes.end()) { // recorded contour terrain connection
            return true;
        }
        bool is_match;
        float min_height, max_height;
        MapHandler::NearestHeightOfRadius(mid_point, PlannerContext::Active().match_distance, min_height, max_height, is_match);
        if (!is_match && (is_contour || !left_node->is_frontier || !right_node->is_frontier)) {
            if (!is_contour) RemoveInvalidTerrainConnection(left_node, right_node);
            return false;
        } 
        if (is_match && (max_height - min_height > PlannerContext::Active().margin_height ||
            std::abs(min_height + PlannerContext::Active().vehicle_height - mid_point.z()) >
                PlannerContext::Active().height_tolerance / 2.0f)) {
            if (!is_contour) RemoveInvalidTerrainConnection(left_node, right_node);
            return false;
        }
        if (!is_contour) {
            if (is_match) RecordValidTerrainConnection(left_node, right_node);
            const auto it = left_node->terrain_votes.find(right_node->id);
            if (it != left_node->terrain_votes.end() && int(it->second) > graph_params_.FinalizeThreshold()) {
                return false;
            }
        }
        return true;
    }

bool DynamicGraph::IsNodeFullyCovered(const NavigationNode::SharedPtr& node) {
    if (node->IsFreeNavigationNode() || node->is_covered) return true;
    const float match_distance = PlannerContext::Active().match_distance;
    const float match_distance_squared = match_distance * match_distance;
    const auto covers = [&](const NavigationNode::SharedPtr& observer) {
        if ((node->position - observer->position).SquaredNorm() < match_distance_squared) {
            return true;
        }
        if (node->free_direction == NodeFreeDirection::PILLAR) {
            return false;
        }
        const auto it = observer->edge_votes.find(node->id);
        if (it == observer->edge_votes.end() || !NodeQuery::IsVoteTrue(it->second)) {
            return false;
        }
        return SurfaceDirection::IsInCoverageDirectionPairs(observer->position - node->position, node);
    };
    if (covers(odometry_node_)) {
        return true;
    }
    for (const auto& nearby_navigation_node : nearby_navigation_nodes_) {
        if (covers(nearby_navigation_node)) {
            return true;
        }
    }
    return false;
}

bool DynamicGraph::IsFrontierNode(const NavigationNode::SharedPtr& node) {
    if (node->is_contour_match) {
        if (node->is_block_frontier || node->is_covered || node->free_direction != NodeFreeDirection::CONVEX ||
            node->contour_node->polygon->perimeter < graph_params_.FrontierPerimeterThreshold()) 
        {
            node->frontier_votes.push_back(0); // non convex frontier or too small
        } else {
            node->frontier_votes.push_back(1); // convex frontier
        }
    } else if (!NodeQuery::IsPointInMarginRange(node->position)) { // if not in margin range, the node won't be deleted
        node->frontier_votes.push_back(0); // non convex frontier
    }
    if (int(node->frontier_votes.size()) > graph_params_.FinalizeThreshold()) {
        node->frontier_votes.pop_front();
    }
    bool is_frontier = NodeQuery::IsVoteTrue(node->frontier_votes);
    if (!node->is_frontier && is_frontier && int(node->frontier_votes.size()) == graph_params_.FinalizeThreshold()) {
        if (!CloudOperations::IsPointNearNewPoints(node->position, true)) {
            is_frontier = false;
        }
    }
    return is_frontier;
}

bool DynamicGraph::HasSimilarConnectionInDirection(const NavigationNode::SharedPtr& from_node,
                                              const NavigationNode::SharedPtr& to_node)
{
    if (from_node->is_odometry || to_node->is_odometry) return false;
    if (NodeQuery::IsTypeInStack(to_node, from_node->contour_connections)) { // release for contour connection
        return false;
    }
    // check from to to node connection
    if (this->HasShorterConnectionInDirection(from_node, to_node)) {
        return true;
    }
    if (this->HasShorterConnectionInDirection(to_node, from_node)) {
        return true;
    }
    return false;
}

bool DynamicGraph::IsInDirectConstraint(const NavigationNode::SharedPtr& left_node,
                                        const NavigationNode::SharedPtr& right_node) 
{
    // check for odom -> frontier connections
    if ((left_node->is_odometry && right_node->is_frontier) || (right_node->is_odometry && left_node->is_frontier)) return true;
    // check node1 -> node2
    if (left_node->free_direction != NodeFreeDirection::PILLAR) {
        Point3D difference_left_to_right = (right_node->position - left_node->position);
        if (!SurfaceDirection::IsOutsideReducedDirections(difference_left_to_right, left_node->surface_directions)) {
            return false;
        }
    }
    // check node1 -> node2
    if (right_node->free_direction != NodeFreeDirection::PILLAR) {
        Point3D difference_right_to_left = (left_node->position - right_node->position);
        if (!SurfaceDirection::IsOutsideReducedDirections(difference_right_to_left, right_node->surface_directions)) {
            return false;
        }
    }
    return true;
}

bool DynamicGraph::IsInContourDirectionConstraint(const NavigationNode::SharedPtr& left_node,
                                            const NavigationNode::SharedPtr& right_node) 
{
    if (left_node->IsFreeNavigationNode() || right_node->IsFreeNavigationNode()) return false;
    // check node1 -> node2
    if (left_node->is_finalized && left_node->free_direction != NodeFreeDirection::PILLAR) {
        const Point3D difference_left_to_right = right_node->position - left_node->position;
        if (!SurfaceDirection::IsInContourDirectionPairs(difference_left_to_right, left_node->surface_directions)) {
            if (left_node->contour_connections.size() < 2) {
                this->ResetNodeFilters(left_node);
            } 
            return false;
        }
    }
    // check node1 -> node2
    if (right_node->is_finalized && right_node->free_direction != NodeFreeDirection::PILLAR) {
        const Point3D difference_right_to_left = left_node->position - right_node->position;
        if (!SurfaceDirection::IsInContourDirectionPairs(difference_right_to_left, right_node->surface_directions)) {
            if (right_node->contour_connections.size() < 2) {
                this->ResetNodeFilters(right_node);
            }
            return false;
        }
    }
    return true;
}

bool DynamicGraph::HasShorterConnectionInDirection(const NavigationNode::SharedPtr& from_node, const NavigationNode::SharedPtr& to_node) {
    bool is_navigation_connection = false;
    bool is_covered_connection = false;
    if (from_node->is_navigation_point && to_node->is_navigation_point) is_navigation_connection = true;
    if (from_node->is_covered && to_node->is_covered) is_covered_connection = true;
    if (from_node->connected_nodes.empty()) return false;
    const Point3D difference = to_node->position - from_node->position;
    const Point3D connection_direction = difference.Normalize();
    const float distance_squared = difference.SquaredNorm();
    const float epsilon = PlannerContext::Active().kEpsilon;
    for (const auto& connected_node : from_node->connected_nodes) {
        if (is_navigation_connection && !connected_node->is_navigation_point) continue;
        if (is_covered_connection && !connected_node->is_covered) continue;
        if (NodeQuery::IsTypeInStack(connected_node, from_node->contour_connections)) continue;
        const Point3D reference_difference = connected_node->position - from_node->position;
        const float reference_distance_squared = reference_difference.SquaredNorm();
        if (connected_node->is_odometry || reference_distance_squared < epsilon * epsilon) continue;
        const Point3D reference_direction = reference_difference.Normalize();
        if ((connection_direction * reference_direction) > connect_angle_cosine_ &&
            distance_squared > reference_distance_squared) {
            return true;
        }
    }
    return false;
}

bool DynamicGraph::UpdateNodePosition(const NavigationNode::SharedPtr& node,
                                      const Point3D& new_position) 
{
    if (node->IsFreeNavigationNode()) {
        this->InitializeNodePosition(node, new_position);
        return true;
    }
    if (node->is_finalized) return true; // finalized node 
    node->position_history.push_back(new_position);
    if (int(node->position_history.size()) > graph_params_.PoolSize()) {
        node->position_history.pop_front();
    }
    // calculate mean nav node position using RANSACS
    std::size_t inlier_size = 0;
    Point3D mean_position = Geometry::RansacPosition(node->position_history, graph_params_.FilterPositionMargin(), inlier_size);
    if (node->position_history.size() > 1) mean_position.set_z(node->position.z()); // keep z value with terrain updates
    node->position = mean_position;
    if (int(inlier_size) > graph_params_.FinalizeThreshold()) {
        return true;
    }
    return false;
}

void DynamicGraph::InitializeNodePosition(const NavigationNode::SharedPtr& node, const Point3D& new_position) {
    node->position_history.clear();
    node->position = new_position;
    node->position_history.push_back(new_position);
}

bool DynamicGraph::UpdateNodeSurfaceDirections(const NavigationNode::SharedPtr& node, std::pair<Point3D, Point3D> current_directions)
{
    if (node->IsFreeNavigationNode()) {
        node->surface_directions = {Point3D(0,0,-1), Point3D(0,0,-1)};
        node->free_direction = NodeFreeDirection::PILLAR;
        return true;
    }
    if (node->is_finalized) return true; // finalized node 
    SurfaceDirection::CorrectDirectionOrder(node->surface_directions, current_directions);
    node->surface_direction_history.push_back(current_directions);
    if (int(node->surface_direction_history.size()) > graph_params_.PoolSize()) {
        node->surface_direction_history.pop_front();
    }
    // calculate mean surface corner direction using RANSACS
    std::size_t inlier_size = 0;
    const std::pair<Point3D, Point3D> mean_directions = SurfaceDirection::RansacSurfaceDirections(node->surface_direction_history, graph_params_.FilterDirectionMargin(), inlier_size);
    if (mean_directions.first == Point3D(0,0,-1) || mean_directions.second == Point3D(0,0,-1)) {
        node->surface_directions = {Point3D(0,0,-1), Point3D(0,0,-1)};
        node->free_direction = NodeFreeDirection::PILLAR;
    } else {
        node->surface_directions = mean_directions;
        this->ReevaluateConvexity(node);
    }
    if (int(inlier_size) > graph_params_.FinalizeThreshold()) {
        return true;
    }
    return false;       
}

void DynamicGraph::ReevaluateConvexity(const NavigationNode::SharedPtr& node) {
    if (!node->is_contour_match || node->contour_node->polygon->is_pillar) return;
    bool is_wall = false;
    const Point3D topology_direction = SurfaceDirection::SurfaceTopologyDirection(node->surface_directions, is_wall);
    if (!is_wall) {
        const Point3D contour_position = node->contour_node->position;
        const Point3D evaluate_point = contour_position + topology_direction * PlannerContext::Active().leaf_size;
        if (Geometry::IsConvexPoint(node->contour_node->polygon, evaluate_point)) {
            node->free_direction = NodeFreeDirection::CONVEX;
        } else {
            node->free_direction = NodeFreeDirection::CONCAVE;
        }
    }
}

void DynamicGraph::ConnectTopTwoContours(const NavigationNode::SharedPtr& node) {
    std::vector<int> contour_vote_sums;
    for (const auto& vote : node->contour_votes) {
        if (NodeQuery::IsVoteTrue(vote.second, false)) {
            contour_vote_sums.push_back(std::accumulate(vote.second.begin(), vote.second.end(), 0));
        }
    }
    std::sort(contour_vote_sums.begin(), contour_vote_sums.end(), std::greater<int>());
    for (const auto& connected_node : node->potential_contours) {
        const auto it = node->contour_votes.find(connected_node->id);
        if (it == node->contour_votes.end()) {
            AERROR << "DG: contour potential node matching error";
            continue;
        }
        const int vote_sum = std::accumulate(it->second.begin(), it->second.end(), 0);
        if (NodeQuery::VoteRankInVotes(vote_sum, contour_vote_sums) < 2 && NodeQuery::IsVoteTrue(it->second, false)) {
            DynamicGraph::AddContourConnection(node, connected_node);
            this->AddEdge(node, connected_node);
        } else if (DynamicGraph::DeleteContourConnection(node, connected_node) && !NodeQuery::IsTypeInStack(connected_node, node->polygon_connections)) {
            this->EraseEdge(node, connected_node);
        }
    }
}

void DynamicGraph::RecordContourVote(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
    if (left_node == right_node) return;
    const auto it1 = left_node->contour_votes.find(right_node->id);
    const auto it2 = right_node->contour_votes.find(left_node->id);
    if (PlannerContext::Active().is_debug) {
        if ((it1 == left_node->contour_votes.end()) != (it2 == right_node->contour_votes.end())) {
            AERROR << "DG: Critical! Contour edge votes queue error.";
        }
    }
    if (it1 == left_node->contour_votes.end() || it2 == right_node->contour_votes.end()) {
        // init contour connection votes
        std::deque<int> vote_queue1(1, 1);
        std::deque<int> vote_queue2(1, 1);
        left_node->contour_votes.insert({right_node->id, vote_queue1});
        right_node->contour_votes.insert({left_node->id, vote_queue2});
        if (!NodeQuery::IsTypeInStack(left_node, right_node->potential_contours) && !NodeQuery::IsTypeInStack(right_node, left_node->potential_contours)) {
            left_node->potential_contours.push_back(right_node);
            right_node->potential_contours.push_back(left_node);
        }
    } else {
        if (PlannerContext::Active().is_debug) {
            if (it1->second.size() != it2->second.size()) AERROR << "DG: contour connection votes are not equal.";
        }
        it1->second.push_back(1);
        it2->second.push_back(1);
        if (int(it1->second.size()) > graph_params_.VotesSize()) {
            it1->second.pop_front();
            it2->second.pop_front();
        }
    }
}

void DynamicGraph::RecordPolygonVote(const NavigationNode::SharedPtr& left_node, 
                                     const NavigationNode::SharedPtr& right_node,
                                     int queue_size,
                                     bool is_reset) 
{
    if (left_node == right_node) return;
    const auto it1 = left_node->edge_votes.find(right_node->id);
    const auto it2 = right_node->edge_votes.find(left_node->id);
    if (PlannerContext::Active().is_debug) {
        if ((it1 == left_node->edge_votes.end()) != (it2 == right_node->edge_votes.end())) {
           AERROR << "DG: Critical! Polygon edge votes queue error.";
        }
    }
    if (it1 == left_node->edge_votes.end() || it2 == right_node->edge_votes.end()) {
        // init polygon edge votes
        std::deque<int> vote_queue1(1, 1);
        std::deque<int> vote_queue2(1, 1);
        left_node->edge_votes.insert({right_node->id, vote_queue1});
        right_node->edge_votes.insert({left_node->id, vote_queue2});
        if (!NodeQuery::IsTypeInStack(left_node, right_node->potential_edges) && !NodeQuery::IsTypeInStack(right_node, left_node->potential_edges)) {
            left_node->potential_edges.push_back(right_node);
            right_node->potential_edges.push_back(left_node);
        }
    } else {
        if (PlannerContext::Active().is_debug) {
            if (it1->second.size() != it2->second.size()) AERROR << "DG: Polygon edge votes are not equal.";
        }
        if (is_reset) {
            it1->second.clear();
            it2->second.clear();
        }
        it1->second.push_back(1);
        it2->second.push_back(1);
        if (int(it1->second.size()) > queue_size) {
            it1->second.pop_front();
            it2->second.pop_front();
        }
    }
}

void DynamicGraph::FillPolygonEdgeConnection(const NavigationNode::SharedPtr& left_node,
                                        const NavigationNode::SharedPtr& right_node,
                                        int queue_size)
{
    if (left_node == right_node) return;
    const auto it1 = left_node->edge_votes.find(right_node->id);
    const auto it2 = right_node->edge_votes.find(left_node->id);
    if (it1 == left_node->edge_votes.end() || it2 == right_node->edge_votes.end()) {
        std::deque<int> vote_queue1(queue_size, 1);
        std::deque<int> vote_queue2(queue_size, 1);
        left_node->edge_votes.insert({right_node->id, vote_queue1});
        right_node->edge_votes.insert({left_node->id, vote_queue2});
        if (!NodeQuery::IsTypeInStack(left_node, right_node->potential_edges) && 
            !NodeQuery::IsTypeInStack(right_node, left_node->potential_edges)) 
        {
            left_node->potential_edges.push_back(right_node);
            right_node->potential_edges.push_back(left_node);
        }
        // Add connections
        if (!NodeQuery::IsTypeInStack(right_node, left_node->polygon_connections) &&
            !NodeQuery::IsTypeInStack(left_node, right_node->polygon_connections)) 
        {
            left_node->polygon_connections.push_back(right_node);
            right_node->polygon_connections.push_back(left_node);
        }
    }
}

void DynamicGraph::FillContourConnection(const NavigationNode::SharedPtr& left_node,
                                    const NavigationNode::SharedPtr& right_node,
                                    int queue_size)
{
    if (left_node == right_node) return;
    const auto it1 = left_node->contour_votes.find(right_node->id);
    const auto it2 = right_node->contour_votes.find(left_node->id);
    std::deque<int> vote_queue1(queue_size, 1);
    std::deque<int> vote_queue2(queue_size, 1);
    if (it1 == left_node->contour_votes.end() || it2 == right_node->contour_votes.end()) {
        // init polygon edge votes
        left_node->contour_votes.insert({right_node->id, vote_queue1});
        right_node->contour_votes.insert({left_node->id, vote_queue2});
        if (!NodeQuery::IsTypeInStack(left_node, right_node->potential_contours) && 
            !NodeQuery::IsTypeInStack(right_node, left_node->potential_contours)) 
        {
            left_node->potential_contours.push_back(right_node);
            right_node->potential_contours.push_back(left_node);
        }
        // Add contours
        DynamicGraph::AddContourConnection(left_node, right_node);
    }
}

void DynamicGraph::FillTrajectoryConnection(const NavigationNode::SharedPtr& left_node,
                                 const NavigationNode::SharedPtr& right_node)
{
    if (left_node == right_node) return;
    const auto it1 = left_node->trajectory_votes.find(right_node->id);
    const auto it2 = right_node->trajectory_votes.find(left_node->id);
    if (it1 == left_node->trajectory_votes.end() || it2 == right_node->trajectory_votes.end()) {
        left_node->trajectory_votes.insert({right_node->id, 0});
        right_node->trajectory_votes.insert({left_node->id, 0});
        // Add connection
        if (!NodeQuery::IsTypeInStack(right_node, left_node->trajectory_connections) &&
            !NodeQuery::IsTypeInStack(left_node, right_node->trajectory_connections)) 
        {   
            left_node->trajectory_connections.push_back(right_node);
            right_node->trajectory_connections.push_back(left_node);
        }
    }
}

void DynamicGraph::DeletePolygonVote(const NavigationNode::SharedPtr& left_node, 
                                     const NavigationNode::SharedPtr& right_node,
                                     int queue_size,
                                     bool is_reset) 
{
    const auto it1 = left_node->edge_votes.find(right_node->id);
    const auto it2 = right_node->edge_votes.find(left_node->id);
    if (it1 == left_node->edge_votes.end() || it2 == right_node->edge_votes.end()) return;
    if (is_reset) {
        it1->second.clear();
        it2->second.clear();
    }
    it1->second.push_back(0);
    it2->second.push_back(0);
    if (int(it1->second.size()) > queue_size) {
        it1->second.pop_front();
        it2->second.pop_front();
    }
}

void DynamicGraph::DeleteContourVote(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr& right_node) {
    const auto it1 = left_node->contour_votes.find(right_node->id);
    const auto it2 = right_node->contour_votes.find(left_node->id);
    if (it1 == left_node->contour_votes.end() || it2 == right_node->contour_votes.end()) return; // no connection (not counter init) in the first place 
    it1->second.push_back(0);
    it2->second.push_back(0);
    if (int(it1->second.size()) > graph_params_.VotesSize()) {
        it1->second.pop_front();
        it2->second.pop_front();
    }
}

bool DynamicGraph::ActivateNavigationNode(const NavigationNode::SharedPtr& node) {
    if (node->is_active) return true;
    if (CloudOperations::IsPointNearNewPoints(node->position, true)) {
        node->is_active = true;
        return true;
    }
    if (node->IsFreeNavigationNode()) {
        const float near_distance = PlannerContext::Active().near_distance;
        const bool is_nearby =
            (node->position - odometry_node_->position).SquaredNorm() < near_distance * near_distance;
        if (is_nearby) {
            node->is_active = true;
            return true;
        }
        if (NodeQuery::IsTypeInStack(node, odometry_node_->connected_nodes)) {
            node->is_active = true;
            return true;
        }
        bool are_connections_active = true;
        for (const auto& connected_node : node->connected_nodes) {
            if (!connected_node->is_active) {
                are_connections_active = false;
                break;
            }
        }
        if ((are_connections_active && !node->connected_nodes.empty())) {
            node->is_active = true;
            return true;
        }
    }
    return false;
}

void DynamicGraph::UpdateGlobalNearNodes() {
    near_navigation_nodes_.clear();
    wide_near_nodes_.clear();
    extended_match_nodes_.clear();
    margin_near_nodes_.clear();
    nearby_navigation_nodes_.clear();
    surrounding_navigation_nodes_.clear();
    near_navigation_nodes_.reserve(global_graph_nodes_.size());
    wide_near_nodes_.reserve(global_graph_nodes_.size());
    extended_match_nodes_.reserve(global_graph_nodes_.size());
    for (const auto& node : global_graph_nodes_) {
        node->is_near_node = false;
        node->is_widely_near  = false;
        if (NodeQuery::IsNodeInExtendedMatchRange(node) && (!node->is_active || MapHandler::IsNavPointOnTerrainNeighbor(node->position, true))) {
            if (node->IsOutsideGoal()) continue;
            if (this->ActivateNavigationNode(node) || node->is_boundary) extended_match_nodes_.push_back(node);
            if (NodeQuery::IsNodeInLocalRange(node) && IsPointOnTerrain(node->position)) {
                wide_near_nodes_.push_back(node);
                node->is_widely_near = true;
                if (node->is_active || node->is_boundary) {
                    near_navigation_nodes_.push_back(node);
                    node->is_near_node = true;
                    if (node->is_navigation_point) {
                        node->position.set_intensity(node->estimated_total_score);
                        nearby_navigation_nodes_.push_back(node);
                        const float half_range = PlannerContext::Active().local_plan_range / 2.0f;
                        if ((node->position - odometry_node_->position).SquaredNorm() <
                            half_range * half_range) {
                            surrounding_navigation_nodes_.push_back(node);
                        }
                    }
                }
            } else if (node->is_active || node->is_boundary) {
                margin_near_nodes_.push_back(node);
            }
        }
    }
    for (const auto& connected_node : odometry_node_->connected_nodes) { // add additional odom connections to wide near stack
        if (connected_node->IsOutsideGoal()) continue;
        if (!connected_node->is_widely_near) {
            wide_near_nodes_.push_back(connected_node);
            connected_node->is_widely_near = true;
        }
        for (const auto& second_hop_node : connected_node->connected_nodes) {
            if (!second_hop_node->is_widely_near && !second_hop_node->IsOutsideGoal()) {
                wide_near_nodes_.push_back(second_hop_node);
                second_hop_node->is_widely_near = true;
            }
        }
    }
    if (!nearby_navigation_nodes_.empty()) { // find the nearest inter_nav node that connect to odom
        std::sort(nearby_navigation_nodes_.begin(), nearby_navigation_nodes_.end(), NavigationNode::IntensityLess());
        for (std::size_t i=0; i<nearby_navigation_nodes_.size(); i++) {
            const NavigationNode::SharedPtr candidate_navigation_node = nearby_navigation_nodes_[i];
            if (NodeQuery::IsTypeInStack(candidate_navigation_node, odometry_node_->potential_edges) && this->IsNavigationPointInRange(candidate_navigation_node)) {
                const float near_distance = PlannerContext::Active().near_distance;
                if (current_navigation_node_ == nullptr || candidate_navigation_node == current_navigation_node_ ||
                    (candidate_navigation_node->position - current_navigation_node_->position).SquaredNorm() <
                        near_distance * near_distance ||
                    NodeQuery::IsTypeInStack(candidate_navigation_node, current_navigation_node_->connected_nodes)) 
                {   
                    this->UpdateCurrentNavigationNode(candidate_navigation_node);  
                } else {
                    is_bridge_navigation_ = true;
                }
                break;
            }
        }
    }
}

bool DynamicGraph::ReevaluateCorner(const NavigationNode::SharedPtr node) {
    if (node->is_boundary) return true;
    if (node->is_navigation_point) {
        if (NodeQuery::IsTypeInStack(node, surrounding_navigation_nodes_) && this->IsNodeInTerrainOccupied(node)) {
            return false;
        }
        return true;
    }
    const bool is_near_new_points = CloudOperations::IsPointNearNewPoints(node->position, false);
    if (is_near_new_points) { // if nearby env changes;
        this->ResetNodeFilters(node);
        if (!node->is_contour_match) this->ResetNodeConnectVotes(node);
    }
    if (!node->is_contour_match) {
        if (NodeQuery::IsPointInMarginRange(node->position) || is_near_new_points) return false;
        return true;
    }
    if (node->is_finalized) return true;

    bool is_position_converged  = false;
    bool are_directions_converged = false;
    if (node->is_contour_match) {
        is_position_converged  = this->UpdateNodePosition(node, node->contour_node->position);
        are_directions_converged = this->UpdateNodeSurfaceDirections(node, node->contour_node->surface_directions);
        if (PlannerContext::Active().is_debug) {
            if(node->free_direction == NodeFreeDirection::UNKNOWN) {
                AERROR << "DG: node free space is unknown.";
            }
        }
    }
    if (is_position_converged && are_directions_converged) node->is_finalized = true;

    return true;
}

bool DynamicGraph::ReevaluateConnectionUsingTerrain(const NavigationNode::SharedPtr& left_node, const NavigationNode::SharedPtr right_node) {
    std::vector<Point3D> terrain_path;
    return terrain_planner_.PlanPathFromNodeToNode(left_node, right_node, terrain_path);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
