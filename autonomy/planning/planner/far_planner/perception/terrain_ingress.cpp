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
    cloud->points.reserve(static_cast<std::size_t>(grid.width() * grid.height()));
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            const auto& cell = grid.At(x, y);
            const bool border = options.occupy_border &&
                (x == 0 || y == 0 || x == grid.width() - 1 || y == grid.height() - 1);
            if (cell.state == autonomy::navigation::CellState::kUnknown &&
                !options.allow_unknown && !border) {
                continue;
            }
            const auto center = grid.CellCenter(x, y);
            pcl::PointXYZI point;
            point.x = static_cast<float>(center.x);
            point.y = static_cast<float>(center.y);
            if (cell.state == autonomy::navigation::CellState::kOccupied || border) {
                point.z = options.vehicle_height;
                point.intensity = 1.0f;
            } else {
                point.z = static_cast<float>(cell.floor_height);
                point.intensity = 0.0f;
            }
            cloud->points.push_back(point);
        }
    }
    FinishCloud(cloud);
    return cloud;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
