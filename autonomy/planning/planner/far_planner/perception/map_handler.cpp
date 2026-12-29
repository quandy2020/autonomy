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
 * @file map_handler.cpp
 * @brief World cloud grids, terrain height, and local occupancy for FAR
 *        (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/map_handler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>

#include <pcl/common/io.h>

#include "autonomy/common/logging.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

int OddCount(int value) {
    return (value % 2 == 0) ? value + 1 : value;
}

void AppendCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& destination,
                 const pcl::PointCloud<pcl::PointXYZI>& source) {
    destination->points.insert(destination->points.end(), source.points.begin(), source.points.end());
}

}  // namespace

pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr MapHandler::kdtree_terrain_clould_;
std::unordered_set<int> MapHandler::neighbor_obs_indices_;
std::unordered_set<int> MapHandler::extend_obs_indices_;
std::vector<int> MapHandler::terrain_grid_occupy_list_;
std::vector<int> MapHandler::terrain_grid_traverse_list_;
std::unique_ptr<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>> MapHandler::world_free_cloud_grid_;
std::unique_ptr<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>> MapHandler::world_obs_cloud_grid_;
std::unique_ptr<Grid<std::vector<float>>> MapHandler::terrain_height_grid_;

void MapHandler::Initialize(const MapHandlerParams& params) {
    map_params_ = params;
    const int row_num = static_cast<int>(std::ceil(map_params_.GridMaxLength() / map_params_.CellLength()));
    const int col_num = row_num;
    int level_num = static_cast<int>(std::ceil(map_params_.GridMaxHeight() / map_params_.CellHeight()));
    neighbor_length_count_ = OddCount(
        static_cast<int>(std::ceil(map_params_.SensorRange() * 2.0f / map_params_.CellLength())) + 1);
    neighbor_height_count_ = 5;
    level_num = OddCount(level_num);

    const Eigen::Vector3i pointcloud_grid_size(row_num, col_num, level_num);
    const Eigen::Vector3d pointcloud_grid_origin(0, 0, 0);
    const Eigen::Vector3d pointcloud_grid_resolution(
        map_params_.CellLength(), map_params_.CellLength(), map_params_.CellHeight());
    pcl::PointCloud<pcl::PointXYZI>::Ptr empty_cloud;
    world_obs_cloud_grid_ = std::make_unique<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>>(
        pointcloud_grid_size, empty_cloud, pointcloud_grid_origin, pointcloud_grid_resolution, 3);
    world_free_cloud_grid_ = std::make_unique<Grid<pcl::PointCloud<pcl::PointXYZI>::Ptr>>(
        pointcloud_grid_size, empty_cloud, pointcloud_grid_origin, pointcloud_grid_resolution, 3);

    const int cell_count = world_obs_cloud_grid_->GetCellNumber();
    for (int i = 0; i < cell_count; ++i) {
        world_obs_cloud_grid_->GetCell(i) = pcl::PointCloud<pcl::PointXYZI>::Ptr(
            new pcl::PointCloud<pcl::PointXYZI>);
        world_free_cloud_grid_->GetCell(i) = pcl::PointCloud<pcl::PointXYZI>::Ptr(
            new pcl::PointCloud<pcl::PointXYZI>);
    }
    global_visited_indices_.assign(cell_count, 0);
    remove_check_list_.assign(cell_count, 0);
    obstacle_modified_list_.assign(cell_count, 0);
    free_modified_list_.assign(cell_count, 0);

    int height_dim = static_cast<int>(std::ceil(
        (map_params_.SensorRange() + map_params_.CellLength()) * 2.0f /
        PlannerContext::Active().robot_diameter));
    height_dim = OddCount(height_dim);
    const Eigen::Vector3i height_grid_size(height_dim, height_dim, 1);
    const Eigen::Vector3d height_grid_origin(0, 0, 0);
    const Eigen::Vector3d height_grid_resolution(
        PlannerContext::Active().robot_diameter, PlannerContext::Active().robot_diameter,
        PlannerContext::Active().leaf_size);
    terrain_height_grid_ = std::make_unique<Grid<std::vector<float>>>(
        height_grid_size, std::vector<float>{}, height_grid_origin, height_grid_resolution, 3);

    const int terrain_cell_count = terrain_height_grid_->GetCellNumber();
    terrain_grid_occupy_list_.assign(terrain_cell_count, 0);
    terrain_grid_traverse_list_.assign(terrain_cell_count, 0);

    inflate_size_ = 1;
    flat_terrain_cloud_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    kdtree_terrain_clould_ = pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr(new pcl::KdTreeFLANN<pcl::PointXYZI>());
    kdtree_terrain_clould_->setSortedResults(false);
}

void MapHandler::ResetGridMapCloud() {
    const int cell_count = world_obs_cloud_grid_->GetCellNumber();
    for (int i = 0; i < cell_count; ++i) {
        world_obs_cloud_grid_->GetCell(i)->clear();
        world_free_cloud_grid_->GetCell(i)->clear();
    }
    std::fill(global_visited_indices_.begin(), global_visited_indices_.end(), 0);
    std::fill(obstacle_modified_list_.begin(), obstacle_modified_list_.end(), 0);
    std::fill(free_modified_list_.begin(), free_modified_list_.end(), 0);
    std::fill(remove_check_list_.begin(), remove_check_list_.end(), 0);
    std::fill(terrain_grid_occupy_list_.begin(), terrain_grid_occupy_list_.end(), 0);
    std::fill(terrain_grid_traverse_list_.begin(), terrain_grid_traverse_list_.end(), 0);
}

void MapHandler::ClearObstacleCellThroughPosition(const Point3D& point) {
    const Eigen::Vector3i point_subscript =
        world_obs_cloud_grid_->PositionToSubscript(point.x(), point.y(), point.z());
    std::vector<Eigen::Vector3i> ray_subscripts;
    world_obs_cloud_grid_->RayTraceSubscripts(robot_cell_subscript_, point_subscript, ray_subscripts);
    const int half_height = neighbor_height_count_ / 2;
    for (const auto& subscript : ray_subscripts) {
        for (int k = -half_height; k <= half_height; ++k) {
            Eigen::Vector3i cell_subscript = subscript;
            cell_subscript.z() += k;
            if (!world_obs_cloud_grid_->InRange(cell_subscript)) continue;
            const int index = world_obs_cloud_grid_->SubscriptToIndex(cell_subscript);
            if (neighbor_obs_indices_.find(index) == neighbor_obs_indices_.end()) continue;
            world_obs_cloud_grid_->GetCell(index)->clear();
            if (world_free_cloud_grid_->GetCell(index)->empty()) {
                global_visited_indices_[index] = 0;
            }
        }
    }
}

void MapHandler::GetCloudOfPoint(const Point3D& center,
                                 const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out,
                                 CloudType type,
                                 bool is_large) {
    cloud_out->clear();
    const Eigen::Vector3i subscript =
        world_obs_cloud_grid_->PositionToSubscript(center.x(), center.y(), center.z());
    const int radius = is_large ? 1 : 0;
    const int half_height = neighbor_height_count_ / 2;
    for (int i = -radius; i <= radius; ++i) {
        for (int j = -radius; j <= radius; ++j) {
            for (int k = -half_height; k <= half_height; ++k) {
                Eigen::Vector3i cell_subscript = subscript;
                cell_subscript.x() += i;
                cell_subscript.y() += j;
                cell_subscript.z() += k;
                if (!world_obs_cloud_grid_->InRange(cell_subscript)) continue;
                if (type == CloudType::kFreeCloud) {
                    AppendCloud(cloud_out, *world_free_cloud_grid_->GetCell(cell_subscript));
                } else if (type == CloudType::kObstacleCloud) {
                    AppendCloud(cloud_out, *world_obs_cloud_grid_->GetCell(cell_subscript));
                } else {
                    if (PlannerContext::Active().is_debug) {
                        AERROR << "MH: Assigned cloud type invalid.";
                    }
                    return;
                }
            }
        }
    }
    cloud_out->width = static_cast<std::uint32_t>(cloud_out->points.size());
    cloud_out->height = 1;
}

void MapHandler::SetMapOrigin(const Point3D& robot_position) {
    const Eigen::Vector3i size = world_obs_cloud_grid_->GetSize();
    Point3D map_origin;
    map_origin.set_x(robot_position.x() - (map_params_.CellLength() * size.x()) / 2.0f);
    map_origin.set_y(robot_position.y() - (map_params_.CellLength() * size.y()) / 2.0f);
    map_origin.set_z(robot_position.z() - (map_params_.CellHeight() * size.z()) / 2.0f -
                     PlannerContext::Active().vehicle_height);
    const Eigen::Vector3d grid_origin(map_origin.x(), map_origin.y(), map_origin.z());
    world_obs_cloud_grid_->SetOrigin(grid_origin);
    world_free_cloud_grid_->SetOrigin(grid_origin);
    is_init_ = true;
    if (PlannerContext::Active().is_debug) {
        AINFO << "MH: Global Cloud Map Grid Initialized.";
    }
}

void MapHandler::UpdateRobotPosition(const Point3D& odometry_position) {
    if (!is_init_) SetMapOrigin(odometry_position);
    robot_cell_subscript_ = world_obs_cloud_grid_->PositionToSubscript(
        Eigen::Vector3d(odometry_position.x(), odometry_position.y(), odometry_position.z()));
    neighbor_free_indices_.clear();
    neighbor_obs_indices_.clear();
    const int half_length = neighbor_length_count_ / 2;
    const int half_height = neighbor_height_count_ / 2;
    Eigen::Vector3i neighbor_subscript;
    for (int i = -half_length; i <= half_length; ++i) {
        neighbor_subscript.x() = robot_cell_subscript_.x() + i;
        for (int j = -half_length; j <= half_length; ++j) {
            neighbor_subscript.y() = robot_cell_subscript_.y() + j;
            neighbor_subscript.z() = robot_cell_subscript_.z() - half_height - 1;
            if (world_obs_cloud_grid_->InRange(neighbor_subscript)) {
                neighbor_free_indices_.insert(world_obs_cloud_grid_->SubscriptToIndex(neighbor_subscript));
            }
            for (int k = -half_height; k <= half_height; ++k) {
                neighbor_subscript.z() = robot_cell_subscript_.z() + k;
                if (world_obs_cloud_grid_->InRange(neighbor_subscript)) {
                    const int index = world_obs_cloud_grid_->SubscriptToIndex(neighbor_subscript);
                    neighbor_obs_indices_.insert(index);
                    neighbor_free_indices_.insert(index);
                }
            }
        }
    }
    SetTerrainHeightGridOrigin(odometry_position);
}

void MapHandler::SetTerrainHeightGridOrigin(const Point3D& robot_position) {
    const Eigen::Vector3d resolution = terrain_height_grid_->GetResolution();
    const Eigen::Vector3i size = terrain_height_grid_->GetSize();
    Eigen::Vector3d grid_origin;
    grid_origin.x() = robot_position.x() - (resolution.x() * size.x()) / 2.0f;
    grid_origin.y() = robot_position.y() - (resolution.y() * size.y()) / 2.0f;
    grid_origin.z() = -(resolution.z() * size.z()) / 2.0f;
    terrain_height_grid_->SetOrigin(grid_origin);
}

void MapHandler::GetSurroundObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud) {
    if (!is_init_) return;
    obstacle_cloud->clear();
    for (const int index : neighbor_obs_indices_) {
        const auto& cell = world_obs_cloud_grid_->GetCell(index);
        if (cell->empty()) continue;
        AppendCloud(obstacle_cloud, *cell);
    }
    obstacle_cloud->width = static_cast<std::uint32_t>(obstacle_cloud->points.size());
    obstacle_cloud->height = 1;
}

void MapHandler::GetSurroundFreeCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud) {
    if (!is_init_) return;
    free_cloud->clear();
    for (const int index : neighbor_free_indices_) {
        const auto& cell = world_free_cloud_grid_->GetCell(index);
        if (cell->empty()) continue;
        AppendCloud(free_cloud, *cell);
    }
    free_cloud->width = static_cast<std::uint32_t>(free_cloud->points.size());
    free_cloud->height = 1;
}

void MapHandler::UpdateObstacleCloudGrid(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud) {
    if (!is_init_ || obstacle_cloud->empty()) return;
    std::fill(obstacle_modified_list_.begin(), obstacle_modified_list_.end(), 0);
    pcl::PointCloud<pcl::PointXYZI>::Ptr valid_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    valid_cloud->points.reserve(obstacle_cloud->points.size());
    for (const auto& point : obstacle_cloud->points) {
        const Eigen::Vector3i subscript =
            world_obs_cloud_grid_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z));
        if (!world_obs_cloud_grid_->InRange(subscript)) continue;
        const int index = world_obs_cloud_grid_->SubscriptToIndex(subscript);
        if (neighbor_obs_indices_.find(index) == neighbor_obs_indices_.end()) continue;
        world_obs_cloud_grid_->GetCell(index)->points.push_back(point);
        valid_cloud->points.push_back(point);
        obstacle_modified_list_[index] = 1;
        global_visited_indices_[index] = 1;
    }
    *obstacle_cloud = *valid_cloud;
    for (int i = 0; i < world_obs_cloud_grid_->GetCellNumber(); ++i) {
        if (obstacle_modified_list_[i] == 1) {
            CloudOperations::FilterCloud(world_obs_cloud_grid_->GetCell(i),
                                         PlannerContext::Active().leaf_size);
        }
    }
}

void MapHandler::UpdateFreeCloudGrid(const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud) {
    if (!is_init_ || free_cloud->empty()) return;
    std::fill(free_modified_list_.begin(), free_modified_list_.end(), 0);
    for (const auto& point : free_cloud->points) {
        const Eigen::Vector3i subscript =
            world_free_cloud_grid_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z));
        if (!world_free_cloud_grid_->InRange(subscript)) continue;
        const int index = world_free_cloud_grid_->SubscriptToIndex(subscript);
        world_free_cloud_grid_->GetCell(index)->points.push_back(point);
        free_modified_list_[index] = 1;
        global_visited_indices_[index] = 1;
    }
    for (int i = 0; i < world_free_cloud_grid_->GetCellNumber(); ++i) {
        if (free_modified_list_[i] == 1) {
            CloudOperations::FilterCloud(world_free_cloud_grid_->GetCell(i),
                                         PlannerContext::Active().leaf_size);
        }
    }
}

float MapHandler::TerrainHeightOfPoint(const Point3D& point, bool& is_matched, bool is_search) {
    is_matched = false;
    const Eigen::Vector3i subscript =
        terrain_height_grid_->PositionToSubscript(Eigen::Vector3d(point.x(), point.y(), 0.0f));
    if (terrain_height_grid_->InRange(subscript)) {
        const int index = terrain_height_grid_->SubscriptToIndex(subscript);
        if (terrain_grid_traverse_list_[index] != 0) {
            is_matched = true;
            return terrain_height_grid_->GetCell(index)[0];
        }
    }
    if (is_search) {
        float matched_distance_squared = 0.f;
        return NearestHeightOfPoint(point, matched_distance_squared);
    }
    return point.z();
}

float MapHandler::NearestTerrainHeightOfNavPoint(const Point3D& point, bool& is_associated) {
    const float terrain_query_height = point.z() - PlannerContext::Active().vehicle_height;
    const Eigen::Vector3i origin_subscript = world_free_cloud_grid_->PositionToSubscript(
        Eigen::Vector3d(point.x(), point.y(), terrain_query_height));
    is_associated = false;
    if (!world_free_cloud_grid_->InRange(origin_subscript)) {
        return terrain_query_height;
    }

    auto search_vertical = [&](int step, Eigen::Vector3i& found_subscript, float& terrain_height) {
        Eigen::Vector3i cursor = origin_subscript;
        while (world_free_cloud_grid_->InRange(cursor)) {
            const auto& cell = world_free_cloud_grid_->GetCell(cursor);
            if (!cell->empty()) {
                terrain_height = 0.0f;
                for (const auto& pcl_point : cell->points) {
                    terrain_height += pcl_point.z;
                }
                terrain_height /= static_cast<float>(cell->points.size());
                found_subscript = cursor;
                return true;
            }
            cursor.z() += step;
        }
        return false;
    };

    Eigen::Vector3i down_subscript = origin_subscript;
    Eigen::Vector3i up_subscript = origin_subscript;
    float down_height = terrain_query_height;
    float up_height = terrain_query_height;
    const bool found_down = search_vertical(-1, down_subscript, down_height);
    const bool found_up = search_vertical(1, up_subscript, up_height);
    is_associated = found_down || found_up;
    if (found_up && found_down) {
        return (up_subscript.z() - origin_subscript.z() < origin_subscript.z() - down_subscript.z())
                   ? up_height
                   : down_height;
    }
    if (found_up) return up_height;
    return down_height;
}

bool MapHandler::IsNavPointOnTerrainNeighbor(const Point3D& point, bool is_extend) {
    const float height = point.z() - PlannerContext::Active().vehicle_height;
    const Eigen::Vector3i subscript = world_obs_cloud_grid_->PositionToSubscript(
        Eigen::Vector3d(point.x(), point.y(), height));
    if (!world_obs_cloud_grid_->InRange(subscript)) return false;
    const int index = world_obs_cloud_grid_->SubscriptToIndex(subscript);
    if (is_extend) {
        return extend_obs_indices_.find(index) != extend_obs_indices_.end();
    }
    return neighbor_obs_indices_.find(index) != neighbor_obs_indices_.end();
}

void MapHandler::AdjustNodesHeight(const std::vector<NavigationNode::SharedPtr>& nodes) {
    if (nodes.empty()) return;
    for (const auto& node : nodes) {
        if (!node->is_active || node->is_boundary || node->IsFreeNavigationNode() ||
            node->IsOutsideGoal() || !NodeQuery::IsPointInLocalRange(node->position, true)) {
            continue;
        }
        bool is_matched = false;
        float terrain_height = TerrainHeightOfPoint(node->position, is_matched, false);
        if (!is_matched) continue;
        terrain_height += PlannerContext::Active().vehicle_height;
        if (node->position_history.empty()) {
            node->position.set_z(terrain_height);
        } else {
            node->position_history.back().set_z(terrain_height);
            node->position.set_z(Geometry::AveragePoints(node->position_history).z());
        }
    }
}

void MapHandler::AdjustContourNodeHeight(const std::vector<ContourNode::SharedPtr>& contour_nodes) {
    if (contour_nodes.empty()) return;
    const float max_height =
        PlannerContext::Active().robot_position.z() + PlannerContext::Active().height_tolerance;
    const float min_height =
        PlannerContext::Active().robot_position.z() - PlannerContext::Active().height_tolerance;
    for (const auto& contour_node : contour_nodes) {
        float min_terrain_height = 0.f;
        float max_terrain_height = 0.f;
        NearestHeightOfRadius(contour_node->position, PlannerContext::Active().match_distance,
                              min_terrain_height, max_terrain_height,
                              contour_node->is_ground_associated);
        if (contour_node->is_ground_associated) {
            contour_node->position.set_z(min_terrain_height + PlannerContext::Active().vehicle_height);
        } else {
            contour_node->position.set_z(
                TerrainHeightOfPoint(contour_node->position, contour_node->is_ground_associated, true) +
                PlannerContext::Active().vehicle_height);
        }
        contour_node->position.set_z(
            std::max(std::min(contour_node->position.z(), max_height), min_height));
    }
}

void MapHandler::ObstacleNeighborCloudWithTerrain(std::unordered_set<int>& neighbor_obstacle,
                                                  std::unordered_set<int>& extend_terrain_obstacle) {
    std::unordered_set<int> neighbor_copy = neighbor_obstacle;
    neighbor_obstacle.clear();
    const float radius = map_params_.CellLength() * 0.7071f;
    for (const int index : neighbor_copy) {
        const Point3D position = Point3D(world_obs_cloud_grid_->IndexToPosition(index));
        bool in_range = false;
        float min_height = 0.f;
        float max_height = 0.f;
        NearestHeightOfRadius(position, radius, min_height, max_height, in_range);
        if (in_range && position.z() + map_params_.CellHeight() > min_height &&
            position.z() - map_params_.CellHeight() <
                max_height + PlannerContext::Active().height_tolerance) {
            neighbor_obstacle.insert(index);
        }
    }
    extend_terrain_obstacle.clear();
    const std::array<int, 2> inflate_offsets{-1, 0};
    for (const int index : neighbor_obstacle) {
        const Eigen::Vector3i center = world_obs_cloud_grid_->IndexToSubscript(index);
        for (const int offset : inflate_offsets) {
            Eigen::Vector3i subscript = center;
            subscript.z() += offset;
            if (!world_obs_cloud_grid_->InRange(subscript)) continue;
            extend_terrain_obstacle.insert(world_obs_cloud_grid_->SubscriptToIndex(subscript));
        }
    }
}

void MapHandler::UpdateTerrainHeightGrid(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& terrain_height_cloud) {
    if (free_cloud->empty()) return;
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_free(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::copyPointCloud(*free_cloud, *filtered_free);
    CloudOperations::FilterCloud(filtered_free, terrain_height_grid_->GetResolution());
    std::fill(terrain_grid_occupy_list_.begin(), terrain_grid_occupy_list_.end(), 0);
    std::vector<Eigen::Vector3i> neighbor_subscripts;
    for (const auto& point : filtered_free->points) {
        const Eigen::Vector3i center =
            terrain_height_grid_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, 0.0f));
        Expansion2D(center, neighbor_subscripts, inflate_size_);
        for (const auto& subscript : neighbor_subscripts) {
            if (!terrain_height_grid_->InRange(subscript)) continue;
            const int index = terrain_height_grid_->SubscriptToIndex(subscript);
            if (terrain_grid_occupy_list_[index] == 0) {
                terrain_height_grid_->GetCell(index).assign(1, point.z);
            } else {
                terrain_height_grid_->GetCell(index).push_back(point.z);
            }
            terrain_grid_occupy_list_[index] = 1;
        }
    }
    TraversableAnalysis(terrain_height_cloud);
    if (terrain_height_cloud->empty()) {
        CloudOperations::ClearKdTree(flat_terrain_cloud_, kdtree_terrain_clould_);
    } else {
        AssignFlatTerrainCloud(terrain_height_cloud, flat_terrain_cloud_);
        kdtree_terrain_clould_->setInputCloud(flat_terrain_cloud_);
    }
    ObstacleNeighborCloudWithTerrain(neighbor_obs_indices_, extend_obs_indices_);
}

void MapHandler::TraversableAnalysis(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& terrain_height_cloud) {
    const Eigen::Vector3i robot_subscript = terrain_height_grid_->PositionToSubscript(
        Eigen::Vector3d(PlannerContext::Active().robot_position.x(),
                        PlannerContext::Active().robot_position.y(), 0.0f));
    terrain_height_cloud->clear();
    if (!terrain_height_grid_->InRange(robot_subscript)) {
        AWARN << "MH: terrain height analysis error: robot position is not in range";
        return;
    }
    const float height_threshold = map_params_.HeightVoxelDim();
    std::fill(terrain_grid_traverse_list_.begin(), terrain_grid_traverse_list_.end(), 0);

    auto is_traversable_neighbor = [&](int current_id, int neighbor_id) {
        if (terrain_grid_occupy_list_[neighbor_id] == 0) return false;
        const float current_height = terrain_height_grid_->GetCell(current_id)[0];
        float neighbor_height = 0.0f;
        int count = 0;
        for (const float sample : terrain_height_grid_->GetCell(neighbor_id)) {
            if (std::abs(sample - current_height) > height_threshold) continue;
            neighbor_height += sample;
            ++count;
        }
        if (count > 0) {
            terrain_height_grid_->GetCell(neighbor_id).assign(
                1, neighbor_height / static_cast<float>(count));
            return true;
        }
        return false;
    };

    auto add_traverse_point = [&](int index) {
        Eigen::Vector3d position = terrain_height_grid_->IndexToPosition(index);
        position.z() = terrain_height_grid_->GetCell(index)[0];
        terrain_height_cloud->points.push_back(CloudOperations::ToPclPoint(Point3D(position)));
        terrain_grid_traverse_list_[index] = 1;
    };

    const int robot_index = terrain_height_grid_->SubscriptToIndex(robot_subscript);
    const std::array<int, 4> dx = {-1, 0, 1, 0};
    const std::array<int, 4> dy = {0, 1, 0, -1};
    std::deque<int> queue;
    bool is_robot_terrain_init = false;
    std::unordered_set<int> visited;
    queue.push_back(robot_index);
    visited.insert(robot_index);
    while (!queue.empty()) {
        const int current_id = queue.front();
        queue.pop_front();
        if (terrain_grid_occupy_list_[current_id] != 0) {
            if (!is_robot_terrain_init) {
                float average_height = 0.0f;
                int count = 0;
                for (const float sample : terrain_height_grid_->GetCell(current_id)) {
                    if (std::abs(sample - PlannerContext::Active().robot_position.z() +
                                 PlannerContext::Active().vehicle_height) > height_threshold) {
                        continue;
                    }
                    average_height += sample;
                    ++count;
                }
                if (count > 0) {
                    average_height /= static_cast<float>(count);
                    terrain_height_grid_->GetCell(current_id).assign(1, average_height);
                    add_traverse_point(current_id);
                    is_robot_terrain_init = true;
                    queue.clear();
                }
            } else {
                add_traverse_point(current_id);
            }
        } else if (is_robot_terrain_init) {
            continue;
        }
        const Eigen::Vector3i current_subscript = terrain_height_grid_->IndexToSubscript(current_id);
        for (int i = 0; i < 4; ++i) {
            Eigen::Vector3i neighbor_subscript = current_subscript;
            neighbor_subscript.x() += dx[i];
            neighbor_subscript.y() += dy[i];
            if (!terrain_height_grid_->InRange(neighbor_subscript)) continue;
            const int neighbor_id = terrain_height_grid_->SubscriptToIndex(neighbor_subscript);
            if (!visited.count(neighbor_id) &&
                (!is_robot_terrain_init || is_traversable_neighbor(current_id, neighbor_id))) {
                queue.push_back(neighbor_id);
                visited.insert(neighbor_id);
            }
        }
    }
    terrain_height_cloud->width = static_cast<std::uint32_t>(terrain_height_cloud->points.size());
    terrain_height_cloud->height = 1;
}

void MapHandler::GetNeighborCellCenters(std::vector<Point3D>& neighbor_centers) {
    if (!is_init_) return;
    neighbor_centers.clear();
    neighbor_centers.reserve(neighbor_obs_indices_.size());
    for (const int index : neighbor_obs_indices_) {
        if (global_visited_indices_[index] == 0) continue;
        neighbor_centers.emplace_back(world_obs_cloud_grid_->IndexToPosition(index));
    }
}

void MapHandler::GetOccupancyCellCenters(std::vector<Point3D>& occupancy_centers) {
    if (!is_init_) return;
    occupancy_centers.clear();
    const int cell_count = world_obs_cloud_grid_->GetCellNumber();
    occupancy_centers.reserve(static_cast<std::size_t>(cell_count));
    for (int index = 0; index < cell_count; ++index) {
        if (global_visited_indices_[index] == 0) continue;
        occupancy_centers.emplace_back(world_obs_cloud_grid_->IndexToPosition(index));
    }
}

void MapHandler::RemoveObstacleCloudFromGrid(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud) {
    std::fill(remove_check_list_.begin(), remove_check_list_.end(), 0);
    for (const auto& point : obstacle_cloud->points) {
        const Eigen::Vector3i subscript =
            world_obs_cloud_grid_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z));
        if (!world_free_cloud_grid_->InRange(subscript)) continue;
        remove_check_list_[world_free_cloud_grid_->SubscriptToIndex(subscript)] = 1;
    }
    for (const int index : neighbor_obs_indices_) {
        if (remove_check_list_[index] == 1 && global_visited_indices_[index] == 1) {
            CloudOperations::RemoveOverlapCloud(world_obs_cloud_grid_->GetCell(index), obstacle_cloud);
        }
    }
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
