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
 * @file terrain_planner.cpp
 * @brief Local A* planner on the inflated terrain occupancy grid
 *        (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/terrain_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <queue>
#include <unordered_set>

#include "autonomy/common/logging.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

using Marker = automsgs::msgs::visualization_msgs::Marker;

}  // namespace

void TerrainPlanner::Initialize(const TerrainPlannerParams& params) {
    params_ = params;
    row_count_ = static_cast<int>(std::ceil(
        (PlannerContext::Active().local_plan_range + params_.Radius()) * 2.0f / params_.VoxelSize()));
    column_count_ = row_count_;
    const Eigen::Vector3i grid_size(row_count_, column_count_, 1);
    const Eigen::Vector3d grid_origin(0, 0, 0);
    const Eigen::Vector3d grid_resolution(params_.VoxelSize(), params_.VoxelSize(), params_.VoxelSize());
    terrain_grids_ = std::make_unique<Grid<std::shared_ptr<TerrainNode>>>(
        grid_size, nullptr, grid_origin, grid_resolution, 3);
    AllocateGridNodes();
    visualization_paths_.clear();
}

void TerrainPlanner::UpdateCenterNode(const NavigationNode::SharedPtr& node) {
    if (node == nullptr) return;
    center_node_ = node;
    center_position_ = node->position;
    Eigen::Vector3d grid_origin;
    grid_origin.x() = center_position_.x() - (params_.VoxelSize() * row_count_) / 2.0f;
    grid_origin.y() = center_position_.y() - (params_.VoxelSize() * column_count_) / 2.0f;
    grid_origin.z() = center_position_.z() - params_.VoxelSize() / 2.0f;
    terrain_grids_->SetOrigin(grid_origin);
    is_grids_init_ = true;
    ResetGridsPositions();
    ResetGridsOccupancy();
}

void TerrainPlanner::SetLocalTerrainObstacleCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud) {
    if (!is_grids_init_ || obstacle_cloud->empty()) return;
    const int inflate = params_.InflateSize();
    for (const auto& point : obstacle_cloud->points) {
        const Eigen::Vector3i center = terrain_grids_->PositionToSubscript(
            Eigen::Vector3d(point.x, point.y, center_position_.z()));
        for (int i = -inflate; i <= inflate; ++i) {
            for (int j = -inflate; j <= inflate; ++j) {
                Eigen::Vector3i subscript;
                subscript.x() = center.x() + i;
                subscript.y() = center.y() + j;
                subscript.z() = 0;
                if (!terrain_grids_->InRange(subscript)) continue;
                terrain_grids_->GetCell(terrain_grids_->SubscriptToIndex(subscript))->is_occupied = true;
            }
        }
    }
}

bool TerrainPlanner::PlanPathFromPointToPoint(const Point3D& from_point, const Point3D& to_point,
                                              std::vector<Point3D>& path) {
    path.clear();
    if (!is_grids_init_) return false;
    ResetGridsPlanStatus();
    const Eigen::Vector3i start_subscript = terrain_grids_->PositionToSubscript(
        Eigen::Vector3d(from_point.x(), from_point.y(), center_position_.z()));
    const Eigen::Vector3i end_subscript = terrain_grids_->PositionToSubscript(
        Eigen::Vector3d(to_point.x(), to_point.y(), center_position_.z()));
    if (!terrain_grids_->InRange(start_subscript) || !terrain_grids_->InRange(end_subscript)) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "TP: two interval navigation nodes are not in terrain planning range.";
        }
        return false;
    }
    const std::shared_ptr<TerrainNode> start_node =
        terrain_grids_->GetCell(terrain_grids_->SubscriptToIndex(start_subscript));
    const std::shared_ptr<TerrainNode> end_node =
        terrain_grids_->GetCell(terrain_grids_->SubscriptToIndex(end_subscript));
    const Point3D unit_axis = (to_point - from_point).Normalize();
    const float length = (to_point - from_point).Norm();
    const float clearance = PlannerContext::Active().navigation_clearance_distance;
    const float radius = params_.Radius();

    auto in_cylinder = [&](const std::shared_ptr<TerrainNode>& node) {
        const Point3D offset = node->position - from_point;
        const float projection = offset * unit_axis;
        if (projection < -clearance || projection > length + clearance) {
            return false;
        }
        return (offset - unit_axis * projection).Norm() <= radius;
    };

    const std::array<int, 8> dx = {1, 1, 0, -1, -1, 0, 1, -1};
    const std::array<int, 8> dy = {0, 1, 1, 0, 1, -1, -1, -1};
    start_node->graph_score = 0.0f;
    std::unordered_set<int> open_set;
    std::priority_queue<std::shared_ptr<TerrainNode>, std::vector<std::shared_ptr<TerrainNode>>,
                        TerrainNode::FScoreGreater>
        open_queue;
    std::unordered_set<int> closed_set;
    open_queue.push(start_node);
    open_set.insert(start_node->id);
    while (!open_set.empty()) {
        const std::shared_ptr<TerrainNode> current = open_queue.top();
        if (current == end_node) {
            ExtractPath(end_node, path);
            break;
        }
        open_queue.pop();
        open_set.erase(current->id);
        closed_set.insert(current->id);
        for (int i = 0; i < 8; ++i) {
            Eigen::Vector3i subscript = terrain_grids_->IndexToSubscript(current->id);
            subscript.x() += dx[i];
            subscript.y() += dy[i];
            subscript.z() = 0;
            if (!terrain_grids_->InRange(subscript)) continue;
            const std::shared_ptr<TerrainNode> neighbor =
                terrain_grids_->GetCell(terrain_grids_->SubscriptToIndex(subscript));
            if (closed_set.count(neighbor->id) ||
                (neighbor->is_occupied && neighbor != end_node) || !in_cylinder(neighbor)) {
                continue;
            }
            const float tentative_score = current->graph_score + EuclideanCost(current, neighbor);
            if (tentative_score < neighbor->graph_score) {
                neighbor->parent = current;
                neighbor->graph_score = tentative_score;
                neighbor->f_score = tentative_score + EuclideanCost(neighbor, end_node);
                if (!open_set.count(neighbor->id)) {
                    open_queue.push(neighbor);
                    open_set.insert(neighbor->id);
                }
            }
        }
    }
    if (!path.empty()) {
        visualization_paths_.push_back(path);
    }
    return !path.empty();
}

void TerrainPlanner::ExtractPath(const std::shared_ptr<TerrainNode>& end_node,
                                 std::vector<Point3D>& path) {
    path.clear();
    std::shared_ptr<TerrainNode> current = end_node;
    while (current != nullptr) {
        path.push_back(current->position);
        current = current->parent;
    }
    std::reverse(path.begin(), path.end());
}

void TerrainPlanner::VisualPaths() {
    Marker terrain_paths_marker;
    terrain_paths_marker.set_type(Marker::LINE_LIST);
    DPVisualizer::SetMarker(VizColor::kOrange, "terrain_path", 0.3f, 0.85f, terrain_paths_marker);

    auto draw_path = [&](const std::vector<Point3D>& path) {
        if (path.size() < 2) return;
        automsgs::msgs::geometry_msgs::Point last_point = CloudConvert::ToGeometryPoint(path[0]);
        for (std::size_t i = 1; i < path.size(); ++i) {
            *terrain_paths_marker.add_points() = last_point;
            last_point = CloudConvert::ToGeometryPoint(path[i]);
            *terrain_paths_marker.add_points() = last_point;
        }
    };

    for (const auto& path : visualization_paths_) {
        draw_path(path);
    }
    visualization_paths_.clear();
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
