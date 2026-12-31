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
 * @file terrain_ingress.cpp
 * @brief Occupancy GridMap to FAR terrain-cloud adapter (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/terrain_ingress.hpp"

#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

void FinishCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = true;
}

}  // namespace

pcl::PointCloud<pcl::PointXYZI>::Ptr TerrainIngress::PointsToCloud(
    const std::vector<automsgs::msgs::geometry_msgs::Point>& points, float intensity) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
    cloud->points.reserve(points.size());
    for (const auto& point : points) {
        pcl::PointXYZI pcl_point;
        pcl_point.x = static_cast<float>(point.x());
        pcl_point.y = static_cast<float>(point.y());
        pcl_point.z = static_cast<float>(point.z());
        pcl_point.intensity = intensity;
        cloud->points.push_back(pcl_point);
    }
    FinishCloud(cloud);
    return cloud;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr TerrainIngress::MergeClouds(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& base,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& extra) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
    if (base) *cloud += *base;
    if (extra) *cloud += *extra;
    FinishCloud(cloud);
    return cloud;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr TerrainIngress::GridToTerrainCloud(
    const autonomy::navigation::GridMap& grid, const TerrainIngressOptions& options) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
    const int width = grid.width();
    const int height = grid.height();
    cloud->points.reserve(static_cast<std::size_t>(width * height + 2 * (width + height + 2)));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const auto& cell = grid.At(x, y);
            if (cell.state == autonomy::navigation::CellState::kUnknown &&
                !options.allow_unknown) {
                continue;
            }
            const auto center = grid.CellCenter(x, y);
            pcl::PointXYZI point;
            point.x = static_cast<float>(center.x);
            point.y = static_cast<float>(center.y);
            if (cell.state == autonomy::navigation::CellState::kOccupied) {
                point.z = options.vehicle_height;
                point.intensity = 1.0f;
            } else {
                point.z = static_cast<float>(cell.floor_height);
                point.intensity = 0.0f;
            }
            cloud->points.push_back(point);
        }
    }
    if (options.occupy_border && width > 0 && height > 0) {
        const double res = grid.resolution();
        auto add_border = [&](int gx, int gy) {
            pcl::PointXYZI point;
            point.x = static_cast<float>(grid.origin_x() + (gx + 0.5) * res);
            point.y = static_cast<float>(grid.origin_y() + (gy + 0.5) * res);
            point.z = options.vehicle_height;
            point.intensity = 1.0f;
            cloud->points.push_back(point);
        };
        // Place synthetic border ring 2 cells outside the grid so ContourDetector's
        // 1-voxel dilation stays strictly outside valid free boundary cells.
        for (int x = -2; x <= width + 1; ++x) {
            add_border(x, -2);
            add_border(x, height + 1);
        }
        for (int y = -1; y <= height; ++y) {
            add_border(-2, y);
            add_border(width + 1, y);
        }
    }
    FinishCloud(cloud);
    return cloud;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
