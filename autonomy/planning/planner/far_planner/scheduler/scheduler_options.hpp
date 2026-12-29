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
 * @file scheduler_options.hpp
 * @brief Algorithm options for the scheduler.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCHEDULER_SCHEDULER_OPTIONS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCHEDULER_SCHEDULER_OPTIONS_HPP_

#include <string>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @struct autonomy::planning::planner::far_planner::SchedulerOptions
 * @brief Yaml-aligned thresholds copied into PlannerContext and module params.
 *
 * Fields stay public because the route planner and Load() of each module assign
 * them directly. Defaults match original `default.yaml`.
 */
struct SchedulerOptions {
    // Robot diameter used as the near-node radius.
    float robot_diameter = 0.8f;
    // Vehicle height added to terrain when snapping a goal.
    float vehicle_height = 0.75f;
    // Voxel leaf size used to filter clouds and size grids.
    float voxel_dim = 0.15f;
    // Sensor range that sizes the world map window.
    float sensor_range = 30.0f;
    // Terrain crop range around the robot.
    float terrain_range = 15.0f;
    // Local planner lookahead used when projecting a waypoint.
    float local_planner_range = 5.0f;
    // Original main-loop frequency; native sessions are event driven.
    float main_run_freq = 2.5f;
    // Marker scale ratio written into PlannerContext.
    float viz_ratio = 0.75f;
    // True when goals keep the requested height across floors.
    bool is_multi_layer = false;
    // True to extend a convex waypoint along the free surface direction.
    bool is_viewpoint_extend = true;
    // True to show the OpenCV contour debug image.
    bool is_visual_opencv = false;
    // True to skip scan-based dynamic obstacle handling.
    bool is_static_env = true;
    // True to publish the local navigation boundary.
    bool is_pub_boundary = false;
    // True to emit debug logs from algorithm modules.
    bool is_debug_output = false;
    // True when free-nav and attemptable modes may switch automatically.
    bool is_attempt_autoswitch = true;
    // World frame used by clouds, odometry, and markers.
    std::string world_frame = "map";

    // Floor height used as the vertical map extent.
    float floor_height = 2.5f;
    // Horizontal cell length of the world cloud grid.
    float cell_length = 5.0f;
    // Maximum horizontal length of the world cloud grid.
    float grid_max_length = 1000.0f;
    // Maximum vertical height of the world cloud grid.
    float grid_max_height = 100.0f;

    // Surface-direction noise in degrees.
    float angle_noise_deg = 15.0f;
    // Heading alignment tolerance in degrees.
    float accept_align_deg = 4.0f;
    // Intensity threshold that marks a new obstacle point.
    float new_intensity_thred = 2.0f;
    // Intensity threshold that marks a free-space terrain point.
    float terrain_free_z = 0.2f;
    // Dynamic-obstacle count that triggers a map update.
    int dyobs_update_thred = 4;
    // New-point count required before a vertex is extracted.
    int new_point_counter = 5;
    // Seconds that a stacked dynamic obstacle remains.
    float dynamic_obs_decay_time = 10.0f;
    // Seconds that a stacked new obstacle remains.
    float new_points_decay_time = 1.0f;
    // Obstacle inflation in grid cells.
    int obs_inflate_size = 1;

    // Polygon-vote length for graph connections.
    int connect_votes_size = 10;
    // Consecutive misses that mark a vertex for clearing.
    int clear_dumper_thred = 4;
    // Observations required to finalize a vertex.
    int node_finalize_thred = 6;
    // Position-filter pool size.
    int filter_pool_size = 12;

    // Occupancy-image upsample ratio.
    float contour_resize_ratio = 3.0f;
    // Occupancy count that marks a contour cell as an obstacle.
    int contour_filter_count = 3;

    // Distance at which the robot is treated as having reached the goal.
    float converge_dist = 0.5f;
    // Radius used to reproject a blocked goal into free space.
    float goal_adjust_radius = 2.0f;
    // Free-space vote threshold retained from original yaml.
    int free_counter_thred = 7;
    // Polygon-vote length used when connecting the goal vertex.
    int reach_goal_vote_size = 3;
    // Maximum consecutive cycles that may reuse a recorded path.
    int path_momentum_thred = 3;
    // Distance below which a recorded path may be reused. 0 keeps robot_diameter / 2.
    float momentum_distance = 0.0f;
    // Robot id written into encoded GraphMessenger packets.
    int graph_msger_robot_id = 1;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCHEDULER_SCHEDULER_OPTIONS_HPP_
