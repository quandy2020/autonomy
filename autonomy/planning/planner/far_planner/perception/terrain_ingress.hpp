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
 * @file terrain_ingress.hpp
 * @brief Occupancy GridMap to FAR terrain-cloud adapter.
 *
 * FAR consumes intensity-coded PCL clouds. Native Costmap views are converted
 * here so Scheduler stays independent of GridMap.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_INGRESS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_INGRESS_HPP_

#include <vector>

#include <automsgs/msgs/geometry_msgs/point.pb.h>

#include "autonomy/common/navigation/grid_map.hpp"
#include "autonomy/planning/planner/far_planner/common/point.hpp"
#include "autonomy/planning/planner/far_planner/perception/terrain_ingress_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::TerrainIngress
 * @brief Convert native occupancy and overlay points into FAR terrain clouds.
 */
class TerrainIngress {
public:
    TerrainIngress() = delete;

    /**
     * @brief Convert geometry points into an intensity-coded PCL cloud.
     *
     * @param[in] points Overlay points.
     * @param[in] intensity Intensity written into every point.
     * @return Dense cloud with one point per input sample.
     */
    static pcl::PointCloud<pcl::PointXYZI>::Ptr PointsToCloud(
        const std::vector<automsgs::msgs::geometry_msgs::Point>& points, float intensity);

    /**
     * @brief Concatenate two clouds, treating a null pointer as empty.
     *
     * @param[in] base First cloud.
     * @param[in] extra Second cloud.
     * @return Merged dense cloud.
     */
    static pcl::PointCloud<pcl::PointXYZI>::Ptr MergeClouds(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& base,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& extra);

    /**
     * @brief Convert a GridMap into an intensity-coded terrain cloud.
     *
     * Occupied cells and optional borders use vehicle height and intensity 1.
     * Free cells use the stored floor height and intensity 0. Unknown cells
     * are skipped unless @p options.allow_unknown is true.
     *
     * @param[in] grid Occupancy grid.
     * @param[in] options Unknown-cell, height, and border flags.
     * @return Terrain cloud in the grid frame.
     */
    static pcl::PointCloud<pcl::PointXYZI>::Ptr GridToTerrainCloud(
        const autonomy::navigation::GridMap& grid, const TerrainIngressOptions& options);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_INGRESS_HPP_
