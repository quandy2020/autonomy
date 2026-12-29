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
 * @file planner_context.hpp
 * @brief Per-planner FAR thresholds, robot pose, and working clouds.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_PLANNER_CONTEXT_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_PLANNER_CONTEXT_HPP_

#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <opencv2/core.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>

#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/time_measure.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::PlannerContext
 * @brief FAR algorithm context: thresholds, robot pose, and working clouds.
 *
 * Each Scheduler owns one PlannerContext. Bind selects the instance used by
 * Geometry, CloudOperations, SurfaceDirection, and NodeQuery.
 */
class PlannerContext {
public:
    /**
     * @brief Allocate empty working clouds and kd-trees.
     */
    PlannerContext();

    /**
     * @brief Context bound to the Scheduler that currently holds the runtime lock.
     * @return Active planner context; a process fallback is used before the first bind.
     */
    static PlannerContext& Active();

    /**
     * @brief Bind the context used by FAR algorithm helpers.
     * @param[in] context Context to activate; nullptr restores the process fallback.
     */
    static void Bind(PlannerContext* context);

    // Geometric zero tolerance.
    static constexpr float kEpsilon = 1e-7f;
    // Sentinel distance.
    static constexpr float kInfinity = std::numeric_limits<float>::max();

    // True if the map is treated as static.
    bool is_static_environment = true;
    // True to emit extra diagnostic logs.
    bool is_debug = false;
    // True to reject cross-floor connections.
    bool is_multi_layer = false;

    // Latest robot position in the world frame.
    Point3D robot_position;
    // Odometry node position used by range tests.
    Point3D odometry_position;
    // Map origin recorded at the first odometry sample.
    Point3D map_origin;
    // Free-space sample near the robot.
    Point3D free_odometry_position;

    // Robot diameter used as the near distance.
    float robot_diameter = 0.8f;
    // Surface-direction noise, radians.
    float angle_noise = 0.f;
    // Map cell length.
    float cell_length = 0.f;
    // Map cell height.
    float cell_height = 0.f;
    // Sensor height above the ground.
    float vehicle_height = 0.75f;
    // Voxel leaf size.
    float leaf_size = 0.f;
    // Terrain height voxel size.
    float height_voxel = 0.f;
    // Clearance used by contour matching.
    float navigation_clearance_distance = 0.f;
    // Near-neighbor distance.
    float near_distance = 0.f;
    // Contour-to-navigation match distance.
    float match_distance = 0.f;
    // Edge reproject offset.
    float project_distance = 0.f;
    // Intensity threshold for new obstacle points.
    float new_point_intensity_threshold = 0.f;
    // Local planning sensor range.
    float sensor_range = 0.f;
    // Margin range inside the sensor range.
    float margin_distance = 0.f;
    // Local planner horizon.
    float local_plan_range = 0.f;
    // Height tolerance inside the margin range.
    float margin_height = 0.f;
    // Local terrain crop range.
    float terrain_range = 0.f;
    // Intensity split between free and obstacle.
    float free_space_intensity = 0.f;
    // Dynamic-obstacle stack lifetime, seconds.
    float obstacle_decay_time = 0.f;
    // New-obstacle stack lifetime, seconds.
    float new_decay_time = 0.f;
    // Dynamic-obstacle update counter threshold.
    int dynamic_obstacle_threshold = 0;
    // Neighbor count that marks a new obstacle.
    int new_point_count = 0;
    // Obstacle inflation size in voxels.
    int obstacle_inflate = 0;
    // Same-floor height tolerance.
    float height_tolerance = 0.f;
    // Heading alignment tolerance, radians.
    float accept_alignment = 0.f;
    // Visualization scale.
    float visualization_ratio = 0.f;
    // Unix time of the first odometry sample.
    double system_start_time = 0.0;
    // Named timers for graph / plan stages.
    TimeMeasure timer;
    // Planning world frame.
    std::string world_frame_id;

    // Surrounding obstacle cloud.
    pcl::PointCloud<pcl::PointXYZI>::Ptr surround_obstacle_cloud_;
    // Surrounding free-space cloud.
    pcl::PointCloud<pcl::PointXYZI>::Ptr surround_free_cloud_;
    // Time-stacked new obstacles.
    pcl::PointCloud<pcl::PointXYZI>::Ptr stacked_new_cloud_;
    // Time-stacked dynamic obstacles.
    pcl::PointCloud<pcl::PointXYZI>::Ptr stacked_dynamic_obstacle_cloud_;
    // New obstacles in the current scan.
    pcl::PointCloud<pcl::PointXYZI>::Ptr current_new_cloud_;
    // Dynamic obstacles in the current scan.
    pcl::PointCloud<pcl::PointXYZI>::Ptr current_dynamic_obstacle_cloud_;
    // Current scan cloud.
    pcl::PointCloud<pcl::PointXYZI>::Ptr current_scan_cloud_;
    // Local terrain obstacles.
    pcl::PointCloud<pcl::PointXYZI>::Ptr local_terrain_obstacle_;
    // Local terrain free space.
    pcl::PointCloud<pcl::PointXYZI>::Ptr local_terrain_free_;
    // Kd-tree of stacked new obstacles.
    pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr new_cloud_kd_tree_;
    // Kd-tree used by cluster filtering.
    pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr filter_cloud_kd_tree_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_PLANNER_CONTEXT_HPP_
