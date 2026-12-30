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
 * @file graph_planner.cpp
 * @brief Visibility-graph path search used by Scheduler.
 */

#include "autonomy/planning/planner/far_planner/planning/graph_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <queue>
#include <unordered_set>

#include "autonomy/common/logging.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/planner/far_planner/common/node_query.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/common/surface_direction.hpp"
#include "autonomy/planning/planner/far_planner/contour/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/graph/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/perception/map_handler.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

void GraphPlanner::Initialize(const GraphPlannerParams& params) {
    params_ = params;
    is_goal_initialized_ = false;
    navigation_graph_.clear();
    command_is_free_nav_ = false;
    const int column_count = static_cast<int>(
        std::ceil(params_.AdjustRadius() * 2.0f / PlannerContext::Active().leaf_size));
    const Eigen::Vector3i grid_size(column_count, column_count, 1);
    const Eigen::Vector3d grid_origin(0.0, 0.0, 0.0);
    const Eigen::Vector3d grid_resolution(PlannerContext::Active().leaf_size,
                                          PlannerContext::Active().leaf_size,
                                          PlannerContext::Active().leaf_size);
    free_terrain_grid_ = std::make_unique<Grid<char>>(grid_size, kInitBit, grid_origin,
                                                      grid_resolution, 3);
}

void GraphPlanner::ResetNodeStates(const std::vector<NavigationNode::SharedPtr>& graph) {
    for (const auto& node : graph) {
        node->graph_score = PlannerContext::Active().kInfinity;
        node->estimated_total_score = PlannerContext::Active().kInfinity;
        node->is_traversable = false;
        node->is_free_traversable = false;
        node->parent = nullptr;
        node->free_parent = nullptr;
    }
}

bool GraphPlanner::IsInvalidBoundary(const NavigationNode::SharedPtr& left_node,
                                     const NavigationNode::SharedPtr& right_node) {
    return left_node->is_boundary && right_node->is_boundary &&
           left_node->invalid_boundary.find(right_node->id) != left_node->invalid_boundary.end();
}

float GraphPlanner::EuclideanCost(const NavigationNode::SharedPtr& current_node,
                                  const NavigationNode::SharedPtr& neighbor_node) {
    return (current_node->position - neighbor_node->position).Norm();
}

void GraphPlanner::UpdateGraphTraversability(const NavigationNode::SharedPtr& odometry_node,
                                             const NavigationNode::SharedPtr& goal_node) {
    if (odometry_node == nullptr || navigation_graph_.empty()) {
        AERROR << "GraphPlanner: visibility graph traversability update failed.";
        return;
    }
    odometry_node_ = odometry_node;
    ResetNodeStates(navigation_graph_);

    odometry_node_->graph_score = 0.0f;
    std::unordered_set<std::size_t> open_set;
    std::priority_queue<NavigationNode::SharedPtr, std::vector<NavigationNode::SharedPtr>,
                        NavigationNode::GraphScoreGreater>
        open_queue;
    std::unordered_set<std::size_t> closed_set;
    open_queue.push(odometry_node_);
    open_set.insert(odometry_node_->id);
    while (!open_set.empty()) {
        const NavigationNode::SharedPtr current = open_queue.top();
        open_queue.pop();
        open_set.erase(current->id);
        closed_set.insert(current->id);
        current->is_traversable = true;
        for (const auto& neighbor : current->connected_nodes) {
            if (closed_set.count(neighbor->id) || IsInvalidBoundary(current, neighbor)) continue;
            float distance = EuclideanCost(current, neighbor);
            if (neighbor == goal_node && distance > PlannerContext::Active().kEpsilon &&
                !NodeQuery::IsAtSameLayer(neighbor, current)) {
                const Point3D difference = neighbor->position - current->position;
                const float factor =
                    static_cast<float>(autonomy::common::math::Vec2d(difference.x(), difference.y())
                                           .Length()) /
                    distance;
                if (factor > PlannerContext::Active().kEpsilon) {
                    distance /= factor;
                } else {
                    continue;
                }
            }
            const float tentative_score = current->graph_score + distance;
            if (tentative_score < neighbor->graph_score) {
                neighbor->parent = current;
                neighbor->graph_score = tentative_score;
                if (!open_set.count(neighbor->id)) {
                    open_queue.push(neighbor);
                    open_set.insert(neighbor->id);
                }
            }
        }
    }

    std::priority_queue<NavigationNode::SharedPtr, std::vector<NavigationNode::SharedPtr>,
                        NavigationNode::EstimatedTotalScoreGreater>
        free_queue;
    std::unordered_set<std::size_t> free_open_set;
    closed_set.clear();
    odometry_node_->estimated_total_score = 0.0f;
    free_queue.push(odometry_node_);
    free_open_set.insert(odometry_node_->id);
    while (!free_open_set.empty()) {
        const NavigationNode::SharedPtr current = free_queue.top();
        free_queue.pop();
        free_open_set.erase(current->id);
        closed_set.insert(current->id);
        current->is_free_traversable = true;
        for (const auto& neighbor : current->connected_nodes) {
            if (!neighbor->is_covered || closed_set.count(neighbor->id) ||
                IsInvalidBoundary(current, neighbor)) {
                continue;
            }
            const float distance = EuclideanCost(current, neighbor);
            if (neighbor == goal_node &&
                (!is_goal_in_freespace_ || distance > PlannerContext::Active().terrain_range)) {
                continue;
            }
            const float tentative_score = current->estimated_total_score + distance;
            if (tentative_score < neighbor->estimated_total_score) {
                neighbor->free_parent = current;
                neighbor->estimated_total_score = tentative_score;
                if (!free_open_set.count(neighbor->id)) {
                    free_queue.push(neighbor);
                    free_open_set.insert(neighbor->id);
                }
            }
        }
    }
}

bool GraphPlanner::ShouldResetBlockStatus(const NavigationNode::SharedPtr& node,
                                          const NavigationNode::SharedPtr& goal_node) const {
    if (node->is_odometry || (node->is_near_node && (!node->is_finalized || node->is_frontier))) {
        return true;
    }
    if (!PlannerContext::Active().is_static_environment && node->is_near_node) return true;
    const auto it = node->edge_votes.find(goal_node->id);
    return node->is_near_node && it != node->edge_votes.end() &&
           static_cast<int>(it->second.size()) < params_.VotesSize();
}

bool GraphPlanner::IsValidConnectionToGoal(const NavigationNode::SharedPtr& node,
                                           const NavigationNode::SharedPtr& goal_node) const {
    if (!node->is_traversable || (node->is_block_to_goal && !ShouldResetBlockStatus(node, goal_node))) {
        return false;
    }
    const Point3D difference = goal_node->position - node->position;
    return DynamicGraph::IsConvexConnection(node, goal_node) &&
           (!NodeQuery::IsAtSameLayer(node, goal_node) ||
            SurfaceDirection::IsOutsideReducedDirections(difference, node)) &&
           ContourGraph::IsNavigationToGoalConnectFreePolygon(node, goal_node);
}

void GraphPlanner::UpdateGoalConnections(const NavigationNode::SharedPtr& goal_node) {
    if (goal_node == nullptr || is_use_internavigation_goal_) return;
    for (const auto& node : navigation_graph_) {
        if (node == goal_node) continue;
        if (IsValidConnectionToGoal(node, goal_node)) {
            DynamicGraph::RecordPolygonVote(node, goal_node, params_.VotesSize(), node->is_odometry);
        } else {
            DynamicGraph::DeletePolygonVote(node, goal_node, params_.VotesSize());
        }
        const auto it = goal_node->edge_votes.find(node->id);
        if (it != goal_node->edge_votes.end() && NodeQuery::IsVoteTrue(it->second, false)) {
            DynamicGraph::AddPolygonEdge(node, goal_node);
            DynamicGraph::AddEdge(node, goal_node);
            node->is_block_to_goal = false;
        } else {
            DynamicGraph::ErasePolygonEdge(node, goal_node);
            DynamicGraph::EraseEdge(node, goal_node);
            node->is_block_to_goal = true;
        }
    }
}

bool GraphPlanner::PlanPathToGoal(const NavigationNode::SharedPtr& goal_node,
                                  std::vector<NavigationNode::SharedPtr>& global_path,
                                  NavigationNode::SharedPtr& navigation_node, Point3D& free_goal,
                                  bool& is_fail, bool& is_succeed, bool& is_free_nav) {
    if (!is_goal_initialized_) return false;
    if (odometry_node_ == nullptr || goal_node == nullptr || navigation_graph_.empty()) {
        AERROR << "GraphPlanner: graph or goal is not initialized.";
        return false;
    }
    is_fail = false;
    is_succeed = false;
    global_path.clear();
    free_goal = goal_node->position;
    if (navigation_graph_.size() == 1) {
        global_path.push_back(odometry_node_);
        global_path.push_back(goal_node);
        navigation_node = NextNavigationWaypoint(global_path, goal_node);
        is_free_nav = is_free_nav_goal_;
        return true;
    }
    if ((odometry_node_->position - free_goal).Norm() < params_.ConvergeDistance() ||
        (odometry_node_->position - origin_goal_position_).Norm() < params_.ConvergeDistance()) {
        if (PlannerContext::Active().is_debug) AINFO << "GraphPlanner: goal reached.";
        global_path.push_back(odometry_node_);
        if ((odometry_node_->position - free_goal).Norm() > params_.ConvergeDistance()) {
            free_goal = origin_goal_position_;
            goal_node->position = free_goal;
        }
        is_succeed = true;
        global_path.push_back(goal_node);
        navigation_node = goal_node;
        is_free_nav = is_free_nav_goal_;
        ResetGoal();
        is_goal_initialized_ = false;
        return true;
    }

    if (!command_is_free_nav_) {
        is_free_nav_goal_ = false;
    } else if (goal_node->is_free_traversable) {
        is_free_nav_goal_ = true;
    }
    if (params_.IsAutoswitch() && command_is_free_nav_) {
        is_free_nav_goal_ = goal_node->is_free_traversable ||
                            (is_free_nav_goal_ && is_global_path_initialized_ &&
                             path_momentum_counter_ < params_.MomentumThreshold());
    }
    is_free_nav = is_free_nav_goal_;
    const NavigationNode::SharedPtr reach_node =
        is_free_nav_goal_ ? goal_node->free_parent : goal_node->parent;
    if (reach_node != nullptr) {
        if (is_global_path_initialized_ && path_momentum_counter_ < params_.MomentumThreshold() &&
            last_waypoint_distance_ > params_.AdjustRadius() && reach_node != odometry_node_) {
            const float waypoint_distance = (odometry_node_->position - next_waypoint_).Norm();
            if (waypoint_distance > params_.AdjustRadius() &&
                (odometry_node_->position - last_planning_odometry_).Norm() <
                    params_.MomentumDistance()) {
                global_path = recorded_path_;
                navigation_node = NextNavigationWaypoint(global_path, goal_node);
                ++path_momentum_counter_;
                if (PlannerContext::Active().is_debug) {
                    AINFO << "GraphPlanner: momentum path counter " << path_momentum_counter_
                          << " / " << params_.MomentumThreshold();
                }
                return true;
            }
        }
        std::vector<NavigationNode::SharedPtr> current_path;
        if (ReconstructPath(goal_node, is_free_nav_goal_, current_path)) {
            navigation_node = NextNavigationWaypoint(current_path, goal_node);
            if (is_global_path_initialized_ &&
                path_momentum_counter_ < params_.MomentumThreshold()) {
                const float waypoint_distance =
                    (odometry_node_->position - navigation_node->position).Norm();
                if (last_waypoint_distance_ > params_.AdjustRadius() &&
                    waypoint_distance > params_.AdjustRadius()) {
                    const float heading_dot =
                        (next_waypoint_ - last_planning_odometry_)
                            .NormalizedDot(navigation_node->position - odometry_node_->position);
                    if (heading_dot < 0.0f) {
                        global_path = recorded_path_;
                        navigation_node = NextNavigationWaypoint(global_path, goal_node);
                        ++path_momentum_counter_;
                        if (PlannerContext::Active().is_debug) {
                            AINFO << "GraphPlanner: momentum path counter " << path_momentum_counter_
                                  << " / " << params_.MomentumThreshold();
                        }
                        return true;
                    }
                }
            }
            global_path = current_path;
            RecordPath(global_path);
            return true;
        }
    } else if (is_global_path_initialized_ &&
               path_momentum_counter_ < params_.MomentumThreshold()) {
        global_path = recorded_path_;
        navigation_node = NextNavigationWaypoint(global_path, goal_node);
        ++path_momentum_counter_;
        if (PlannerContext::Active().is_debug) {
            AINFO << "GraphPlanner: momentum path counter " << path_momentum_counter_ << " / "
                  << params_.MomentumThreshold();
        }
        return true;
    } else if (params_.IsAutoswitch() && is_free_nav_goal_) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "GraphPlanner: free navigation failed; switching to attemptable navigation.";
        }
        if (is_global_path_initialized_) {
            global_path = recorded_path_;
            navigation_node = NextNavigationWaypoint(global_path, goal_node);
        } else {
            navigation_node = goal_node;
        }
        is_free_nav_goal_ = false;
        return true;
    } else {
        if (PlannerContext::Active().is_debug) AERROR << "GraphPlanner: failed to reach the goal.";
        ResetGoal();
        is_goal_initialized_ = false;
        is_fail = true;
        return false;
    }
    if (PlannerContext::Active().is_debug) {
        AERROR << "GraphPlanner: unexpected planning error; navigation to the goal failed.";
    }
    ResetGoal();
    is_goal_initialized_ = false;
    is_fail = true;
    return false;
}

bool GraphPlanner::ReconstructPath(const NavigationNode::SharedPtr& goal_node, bool is_free_nav,
                                   std::vector<NavigationNode::SharedPtr>& global_path) const {
    if (goal_node == nullptr || (!is_free_nav && goal_node->parent == nullptr) ||
        (is_free_nav && goal_node->free_parent == nullptr)) {
        AERROR << "GraphPlanner: cannot reconstruct a path; goal or parent is null.";
        return false;
    }
    global_path.clear();
    NavigationNode::SharedPtr current = goal_node;
    global_path.push_back(current);
    while (true) {
        const NavigationNode::SharedPtr parent =
            is_free_nav ? current->free_parent : current->parent;
        if (parent->free_direction != NodeFreeDirection::CONCAVE) {
            global_path.push_back(parent);
        }
        if ((is_free_nav ? parent->free_parent : parent->parent) == nullptr) break;
        current = parent;
    }
    std::reverse(global_path.begin(), global_path.end());
    return true;
}

NavigationNode::SharedPtr GraphPlanner::NextNavigationWaypoint(
    const std::vector<NavigationNode::SharedPtr>& global_path,
    const NavigationNode::SharedPtr& goal_node) const {
    if (global_path.size() < 2) {
        AERROR << "GraphPlanner: global path has fewer than two vertices.";
        return goal_node;
    }
    std::size_t waypoint_index = 1;
    NavigationNode::SharedPtr waypoint = global_path[waypoint_index];
    float distance = (waypoint->position - odometry_node_->position).Norm();
    while (distance < params_.ConvergeDistance()) {
        ++waypoint_index;
        if (waypoint_index >= global_path.size()) break;
        waypoint = global_path[waypoint_index];
        distance = (waypoint->position - odometry_node_->position).Norm();
    }
    return waypoint;
}

void GraphPlanner::RecordPath(const std::vector<NavigationNode::SharedPtr>& global_path) {
    if (global_path.size() < 2) {
        if (PlannerContext::Active().is_debug) {
            AERROR << "GraphPlanner: cannot record a momentum path; planned path is empty.";
        }
        return;
    }
    recorded_path_ = global_path;
    next_waypoint_ = global_path[1]->position;
    last_waypoint_distance_ = (odometry_node_->position - next_waypoint_).Norm();
    is_global_path_initialized_ = true;
    path_momentum_counter_ = 0;
    last_planning_odometry_ = odometry_node_->position;
}

void GraphPlanner::ResetGoal() {
    origin_goal_position_ = Point3D(0, 0, 0);
    is_goal_in_freespace_ = false;
    if (goal_node_ != nullptr) {
        if (!is_use_internavigation_goal_) {
            DynamicGraph::ClearGoalNode(goal_node_);
        } else {
            goal_node_->is_goal = false;
        }
    }
    goal_node_ = nullptr;
}

void GraphPlanner::UpdateGoal(const Point3D& goal) {
    ResetGoal();
    is_use_internavigation_goal_ = false;
    float min_distance = PlannerContext::Active().near_distance;
    for (const auto& node : navigation_graph_) {
        node->is_block_to_goal = false;
        if (!node->is_navigation_point) continue;
        const float distance = (node->position - goal).Norm();
        if (distance < min_distance) {
            is_use_internavigation_goal_ = true;
            goal_node_ = node;
            min_distance = distance;
            goal_node_->is_goal = true;
        }
    }
    if (!is_use_internavigation_goal_) {
        DynamicGraph::CreateNavigationNodeFromPoint(goal, goal_node_, false, false, true);
        DynamicGraph::AddNodeToGraph(goal_node_);
    }
    if (PlannerContext::Active().is_debug) AINFO << "GraphPlanner: new goal updated.";
    is_goal_initialized_ = true;
    is_global_path_initialized_ = false;
    is_terrain_associated_ = false;
    origin_goal_position_ = goal_node_->position;
    is_free_nav_goal_ = command_is_free_nav_;
    next_waypoint_ = Point3D(0, 0, 0);
    last_waypoint_distance_ = 0.0f;
    last_planning_odometry_ = Point3D(0, 0, 0);
    path_momentum_counter_ = 0;
    recorded_path_.clear();
    if (!PlannerContext::Active().is_multi_layer) {
        goal_node_->position.set_z(
            MapHandler::NearestTerrainHeightOfNavPoint(origin_goal_position_, is_terrain_associated_) +
            PlannerContext::Active().vehicle_height);
    }
    ResetFreeTerrainGridOrigin(goal_node_->position);
}

void GraphPlanner::ResetFreeTerrainGridOrigin(const Point3D& center) {
    Eigen::Vector3d grid_origin;
    grid_origin.x() = center.x() - (free_terrain_grid_->GetResolution().x() *
                                    free_terrain_grid_->GetSize().x()) /
                                       2.0;
    grid_origin.y() = center.y() - (free_terrain_grid_->GetResolution().y() *
                                    free_terrain_grid_->GetSize().y()) /
                                       2.0;
    grid_origin.z() = center.z() - (free_terrain_grid_->GetResolution().z() *
                                    free_terrain_grid_->GetSize().z()) /
                                       2.0;
    free_terrain_grid_->SetOrigin(grid_origin);
    grid_center_ = center;
}

void GraphPlanner::ReevaluateGoalPosition(const NavigationNode::SharedPtr& goal_node,
                                          bool is_adjust_height) {
    if (is_use_internavigation_goal_) return;
    if (is_adjust_height && is_global_path_initialized_ && recorded_path_.size() > 1) {
        const auto previous = recorded_path_.end() - 2;
        if (!is_terrain_associated_ || (*previous)->is_odometry) {
            goal_node->position.set_z((*previous)->position.z());
        }
    }
    const Eigen::Vector3i origin_subscript = free_terrain_grid_->PositionToSubscript(
        origin_goal_position_.x(), origin_goal_position_.y(), grid_center_.z());
    const Point3D origin_with_height(origin_goal_position_.x(), origin_goal_position_.y(),
                                     goal_node->position.z());
    const Point3D& odom_position =
        odometry_node_ != nullptr ? odometry_node_->position
                                  : PlannerContext::Active().robot_position;
    if (ContourGraph::ArePointsConnectFreePolygon(origin_with_height, odom_position)) {
        goal_node->position = origin_with_height;
        return;
    }

    const std::array<int, 4> delta_x = {-1, 0, 1, 0};
    const std::array<int, 4> delta_y = {0, 1, 0, -1};
    std::deque<int> queue;
    std::unordered_set<int> visited;
    const int origin_index = free_terrain_grid_->SubscriptToIndex(origin_subscript);
    queue.push_back(origin_index);
    visited.insert(origin_index);
    int valid_index = -1;
    while (!queue.empty()) {
        const int current_index = queue.front();
        queue.pop_front();
        if (free_terrain_grid_->GetCell(current_index) == kFreeBit) {
            valid_index = current_index;
            break;
        }
        for (int i = 0; i < 4; ++i) {
            Eigen::Vector3i neighbor = free_terrain_grid_->IndexToSubscript(current_index);
            neighbor.x() += delta_x[i];
            neighbor.y() += delta_y[i];
            neighbor.z() = 0;
            if (!free_terrain_grid_->InRange(neighbor)) continue;
            const int neighbor_index = free_terrain_grid_->SubscriptToIndex(neighbor);
            if (visited.insert(neighbor_index).second) queue.push_back(neighbor_index);
        }
    }
    if (valid_index != -1 && free_terrain_grid_->InRange(valid_index)) {
        Point3D candidate(free_terrain_grid_->IndexToPosition(valid_index));
        candidate.set_z(goal_node->position.z());
        const float previous_distance = (goal_node->position - origin_with_height).Norm();
        const float candidate_distance = (candidate - origin_with_height).Norm();
        if (std::abs(candidate_distance - previous_distance) > PlannerContext::Active().leaf_size &&
            !ContourGraph::IsEdgeCollideBoundary(goal_node->position, candidate)) {
            if (PlannerContext::Active().is_debug) {
                AINFO << "GraphPlanner: adjusting the goal into free space.";
            }
            goal_node->position = candidate;
        }
    }
    if (NodeQuery::IsNodeInLocalRange(goal_node)) {
        Point3D current_goal = goal_node->position;
        if (ContourGraph::ReprojectPointOutsidePolygons(current_goal,
                                                        PlannerContext::Active().near_distance)) {
            if (PlannerContext::Active().is_debug) {
                AINFO << "GraphPlanner: goal is inside a polygon; reprojected by "
                      << (current_goal - origin_goal_position_).PlanarNorm() << " m.";
            }
            goal_node->position = current_goal;
        }
    }
}

void GraphPlanner::SetAttemptable(bool attemptable) {
    if (command_is_free_nav_ && attemptable) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "GraphPlanner: switching to attemptable planning.";
        }
        command_is_free_nav_ = false;
        path_momentum_counter_ = params_.MomentumThreshold();
    }
    if (!command_is_free_nav_ && !attemptable) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "GraphPlanner: planning without attempting.";
        }
        command_is_free_nav_ = true;
        path_momentum_counter_ = params_.MomentumThreshold();
    }
}

void GraphPlanner::UpdateFreeTerrainGrid(
    const Point3D& center, const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud) {
    const Point3D origin_center(origin_goal_position_.x(), origin_goal_position_.y(), center.z());
    ResetFreeTerrainGridOrigin(origin_center);
    free_terrain_grid_->ReinitializeGrid(kInitBit);
    is_goal_in_freespace_ = false;
    if ((obstacle_cloud && !obstacle_cloud->empty()) || (free_cloud && !free_cloud->empty())) {
        const int inflate = PlannerContext::Active().obstacle_inflate;
        if (obstacle_cloud) {
            for (const auto& point : obstacle_cloud->points) {
                const Eigen::Vector3i cell = free_terrain_grid_->PositionToSubscript(
                    point.x, point.y, grid_center_.z());
                for (int dx = -inflate; dx <= inflate; ++dx) {
                    for (int dy = -inflate; dy <= inflate; ++dy) {
                        Eigen::Vector3i neighbor = cell;
                        neighbor.x() += dx;
                        neighbor.y() += dy;
                        neighbor.z() = 0;
                        if (!free_terrain_grid_->InRange(neighbor)) continue;
                        const int index = free_terrain_grid_->SubscriptToIndex(neighbor);
                        free_terrain_grid_->GetCell(index) =
                            static_cast<char>(free_terrain_grid_->GetCell(index) | kObstacleBit);
                    }
                }
            }
        }
        if (free_cloud) {
            for (const auto& point : free_cloud->points) {
                const Eigen::Vector3i cell = free_terrain_grid_->PositionToSubscript(
                    point.x, point.y, grid_center_.z());
                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        Eigen::Vector3i neighbor = cell;
                        neighbor.x() += dx;
                        neighbor.y() += dy;
                        neighbor.z() = 0;
                        if (!free_terrain_grid_->InRange(neighbor)) continue;
                        const int index = free_terrain_grid_->SubscriptToIndex(neighbor);
                        free_terrain_grid_->GetCell(index) =
                            static_cast<char>(free_terrain_grid_->GetCell(index) | kFreeBit);
                        is_goal_in_freespace_ = true;
                    }
                }
            }
        }
    }
    if (!is_goal_in_freespace_) {
        float min_distance = PlannerContext::Active().kInfinity;
        for (const auto& node : navigation_graph_) {
            if (!node->is_navigation_point) continue;
            const float distance = (node->position - center).PlanarNorm();
            if (distance < PlannerContext::Active().local_plan_range &&
                NodeQuery::IsAtSameLayer(node, goal_node_)) {
                if (distance < min_distance) {
                    goal_node_->position.set_z(node->position.z());
                    min_distance = distance;
                }
                is_goal_in_freespace_ = true;
            }
        }
    }
}

void GraphPlanner::Reset() {
    goal_node_ = nullptr;
    odometry_node_ = nullptr;
    is_goal_initialized_ = false;
    is_use_internavigation_goal_ = false;
    is_global_path_initialized_ = false;
    is_free_nav_goal_ = false;
    is_goal_in_freespace_ = false;
    navigation_graph_.clear();
    recorded_path_.clear();
    path_momentum_counter_ = 0;
    last_waypoint_distance_ = 0.0f;
    origin_goal_position_ = Point3D(0, 0, 0);
    next_waypoint_ = Point3D(0, 0, 0);
    last_planning_odometry_ = Point3D(0, 0, 0);
}

Point3D GraphPlanner::OriginGoalPosition(bool is_adjusted_height) const {
    if (goal_node_ == nullptr) return Point3D(0, 0, 0);
    if (!is_adjusted_height) return origin_goal_position_;
    return Point3D(origin_goal_position_.x(), origin_goal_position_.y(), goal_node_->position.z());
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
