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
 * @file scan_handler.cpp
 * @brief Local scan voxel grid used to extract dynamic obstacles
 *        (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/scan_handler.hpp"

#include <algorithm>
#include <cmath>

#include <pcl/common/distances.h>
#include <pcl/common/io.h>

#include "autonomy/common/math/math.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_operations.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

constexpr char kInitBit = 0;
constexpr char kScanBit = 1;
constexpr char kObstacleBit = 2;
constexpr char kRayBit = 4;

int OddCount(int value) {
    return (value % 2 == 0) ? value + 1 : value;
}

char StatusBit(GridStatus type) {
    switch (type) {
        case GridStatus::kObstacle:
            return kObstacleBit;
        case GridStatus::kRay:
            return kRayBit;
        case GridStatus::kScan:
        default:
            return kScanBit;
    }
}

}  // namespace

void ScanHandler::Initialize(const ScanHandlerParams& params) {
    scan_params_ = params;
    row_count_ = OddCount(static_cast<int>(
        std::ceil(scan_params_.TerrainRange() * 2.0f / scan_params_.VoxelSize())));
    column_count_ = row_count_;
    level_count_ = OddCount(static_cast<int>(
        std::ceil(scan_params_.CeilHeight() * 2.0f / scan_params_.VoxelSize())));
    const Eigen::Vector3i grid_size(row_count_, column_count_, level_count_);
    const Eigen::Vector3d grid_origin(0, 0, 0);
    const Eigen::Vector3d grid_resolution(
        scan_params_.VoxelSize(), scan_params_.VoxelSize(), scan_params_.VoxelSize());
    voxel_grids_ = std::make_unique<Grid<char>>(grid_size, kInitBit, grid_origin, grid_resolution, 3);
    is_grids_init_ = true;
}

void ScanHandler::ReinitializeGrids() {
    if (!is_grids_init_) return;
    voxel_grids_->ReinitializeGrid(kInitBit);
}

void ScanHandler::UpdateRobotPosition(const Point3D& robot_position) {
    if (!is_grids_init_) return;
    SetMapOrigin(robot_position);
}

void ScanHandler::SetMapOrigin(const Point3D& robot_position) {
    Eigen::Vector3d grid_origin;
    grid_origin.x() = robot_position.x() - (scan_params_.VoxelSize() * row_count_) / 2.0f;
    grid_origin.y() = robot_position.y() - (scan_params_.VoxelSize() * column_count_) / 2.0f;
    grid_origin.z() = robot_position.z() - (scan_params_.VoxelSize() * level_count_) / 2.0f;
    voxel_grids_->SetOrigin(grid_origin);
    center_subscript_ = voxel_grids_->PositionToSubscript(
        Eigen::Vector3d(robot_position.x(), robot_position.y(), robot_position.z()));
    center_point_ = CloudOperations::ToPclPoint(robot_position);
}

void ScanHandler::SetCurrentScanCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& scan_cloud,
                                      const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud) {
    if (!is_grids_init_ || scan_cloud->empty()) return;
    pcl::PointCloud<pcl::PointXYZI>::Ptr obstacle_scan(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::copyPointCloud(*scan_cloud, *obstacle_scan);
    CloudOperations::RemoveOverlapCloud(obstacle_scan, free_cloud, true);
    for (const auto& point : obstacle_scan->points) {
        const float range = pcl::euclideanDistance(point, center_point_);
        const int inflate_xy = static_cast<int>(std::ceil(
                                   (range * kHorizontalAngularResolution) / scan_params_.VoxelSize() / 2.0f)) +
                               PlannerContext::Active().obstacle_inflate;
        const int inflate_z = static_cast<int>(std::ceil(
            (range * kVerticalAngularResolution) / scan_params_.VoxelSize() / 2.0f));
        const Eigen::Vector3i center =
            voxel_grids_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z));
        for (int i = -inflate_xy; i <= inflate_xy; ++i) {
            for (int j = -inflate_xy; j <= inflate_xy; ++j) {
                for (int k = -inflate_z; k <= inflate_z; ++k) {
                    Eigen::Vector3i subscript;
                    subscript.x() = center.x() + i;
                    subscript.y() = center.y() + j;
                    subscript.z() = center.z() + k;
                    if (!voxel_grids_->InRange(subscript)) continue;
                    const int index = voxel_grids_->SubscriptToIndex(subscript);
                    voxel_grids_->GetCell(index) = voxel_grids_->GetCell(index) | kScanBit;
                }
            }
        }
    }
    for (const auto& point : scan_cloud->points) {
        SetRayCloud(voxel_grids_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z)));
    }
}

void ScanHandler::SetSurroundObstacleCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
                                           bool is_filter_cloud) {
    if (!is_grids_init_ || obstacle_cloud->empty()) return;
    if (is_filter_cloud) {
        CloudOperations::FilterCloud(obstacle_cloud, scan_params_.VoxelSize());
    }
    for (const auto& point : obstacle_cloud->points) {
        const Eigen::Vector3i subscript =
            voxel_grids_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z));
        if (!voxel_grids_->InRange(subscript)) continue;
        const int index = voxel_grids_->SubscriptToIndex(subscript);
        voxel_grids_->GetCell(index) = voxel_grids_->GetCell(index) | kObstacleBit;
    }
}

void ScanHandler::ExtractDynamicObstacleCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& dynamic_obstacle_cloud) {
    if (!is_grids_init_ || cloud->empty()) return;
    dynamic_obstacle_cloud->clear();
    for (const auto& point : cloud->points) {
        const Eigen::Vector3i subscript =
            voxel_grids_->PositionToSubscript(Eigen::Vector3d(point.x, point.y, point.z));
        if (!voxel_grids_->InRange(subscript)) continue;
        const char cell = voxel_grids_->GetCell(voxel_grids_->SubscriptToIndex(subscript));
        if ((cell | kRayBit) == cell) {
            dynamic_obstacle_cloud->points.push_back(point);
        }
    }
    dynamic_obstacle_cloud->width =
        static_cast<std::uint32_t>(dynamic_obstacle_cloud->points.size());
    dynamic_obstacle_cloud->height = 1;
}

void ScanHandler::SetRayCloud(const Eigen::Vector3i& point_subscript) {
    const Eigen::Vector3i direction = point_subscript - center_subscript_;
    if (direction.squaredNorm() < 1.0) return;
    const Eigen::Vector3i steps(std::abs(direction.x()), std::abs(direction.y()),
                                std::abs(direction.z()));
    const Eigen::Vector3i signs(autonomy::common::SignOfNumber(direction.x()),
                                autonomy::common::SignOfNumber(direction.y()),
                                autonomy::common::SignOfNumber(direction.z()));
    const int major = std::max(steps.x(), std::max(steps.y(), steps.z()));
    const int major_axis = (steps.x() >= steps.y() && steps.x() >= steps.z()) ? 0
                           : (steps.y() >= steps.z())                         ? 1
                                                                              : 2;
    for (int i = 1; i < major; ++i) {
        Eigen::Vector3i subscript = center_subscript_;
        for (int axis = 0; axis < 3; ++axis) {
            const int offset = (axis == major_axis)
                                   ? i
                                   : static_cast<int>(std::floor(
                                         static_cast<float>(i) * static_cast<float>(steps[axis]) /
                                         static_cast<float>(major)));
            subscript[axis] += offset * signs[axis];
        }
        if (!voxel_grids_->InRange(subscript)) break;
        const int index = voxel_grids_->SubscriptToIndex(subscript);
        const char cell = voxel_grids_->GetCell(index);
        if ((cell | kScanBit) == cell) break;
        voxel_grids_->GetCell(index) = cell | kRayBit;
    }
}

void ScanHandler::ExtractGridCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out,
                                   GridStatus type) {
    if (!is_grids_init_) return;
    cloud_out->clear();
    const char bit = StatusBit(type);
    const int cell_count = voxel_grids_->GetCellNumber();
    cloud_out->points.reserve(static_cast<std::size_t>(cell_count));
    for (int index = 0; index < cell_count; ++index) {
        const char cell = voxel_grids_->GetCell(index);
        if ((cell | bit) == cell) {
            cloud_out->points.push_back(IndexToPclPoint(index));
        }
    }
    cloud_out->width = static_cast<std::uint32_t>(cloud_out->points.size());
    cloud_out->height = 1;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
