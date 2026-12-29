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
 * @file options.hpp
 * @brief Plugin settings and session options for one native planner instance.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_OPTIONS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_OPTIONS_HPP_

#include <cstddef>
#include <string>

#include "autonomy/common/navigation/reachability.hpp"
#include "autonomy/planning/planner/far_planner/constants.hpp"
#include "autonomy/planning/planner/far_planner/perception/command_options.hpp"
#include "autonomy/planning/planner/far_planner/perception/scan_handler_options.hpp"
#include "autonomy/planning/proto/planning_options.pb.h"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @struct autonomy::planning::planner::far_planner::PlannerSettings
 * @brief Plugin settings copied from proto and Costmap footprint data.
 *
 * ReadPlannerSettings and FarPlanner assign fields directly. Channel strings
 * follow original FAR topic names; an empty string disables that subscription
 * or publication.
 */
struct PlannerSettings {
    // Native geometry safety, including robot radius after Costmap adoption.
    autonomy::navigation::SafetyOptions safety;
    // Maximum Costmap cells accepted by CostmapReader.
    std::size_t maximum_cells = 2000000;
    // True when the Costmap is already inflated by the robot footprint.
    bool costmap_footprint_inflated = false;
    // Radius used to reproject a blocked goal into free space.
    double goal_adjust_radius = kDefaultGoalAdjustRadius;
    // Maximum consecutive cycles that may reuse a recorded path.
    unsigned momentum_threshold = kDefaultMomentumThreshold;
    // Surrounding terrain PointCloud2 channel.
    std::string terrain_cloud_channel = kDefaultTerrainCloudChannel;
    // Scan PointCloud2 channel used for dynamic obstacles.
    std::string scan_cloud_channel = kDefaultScanCloudChannel;
    // RGB-D PointCloud2 channel; original FAR does not consume it.
    std::string rgbd_cloud_channel;
    // Local terrain PointCloud2 channel.
    std::string local_terrain_cloud_channel = kDefaultLocalTerrainCloudChannel;
    // Decoded visibility-graph import channel.
    std::string decoded_graph_channel = kDefaultDecodedGraphChannel;
    // Graph reset command channel.
    std::string reset_graph_channel = kDefaultResetGraphChannel;
    // Graph update enable channel.
    std::string update_graph_channel = kDefaultUpdateGraphChannel;
    // Attemptable / free-nav command channel.
    std::string attemptable_channel = kDefaultAttemptableChannel;
    // Odometry channel.
    std::string odom_channel = kDefaultOdomChannel;
    // Encoded robot visibility-graph publication channel.
    std::string robot_vgraph_channel = kDefaultRobotVGraphChannel;
    // Robot diameter written into SchedulerOptions.
    double robot_diameter = kDefaultRobotDim;
    // True to skip scan-based dynamic obstacle handling.
    bool is_static_env = true;
    // Sensor range written into SchedulerOptions.
    double sensor_range = 30.0;
    // Floor height written into SchedulerOptions.
    double ceil_height = 2.5;
    // True to keep and publish the local navigation boundary.
    bool is_pub_boundary = false;
    // Local navigation boundary channel.
    std::string boundary_channel = kDefaultBoundaryChannel;
    // Voxel size written into SchedulerOptions.
    double voxel_dim = 0.15;
    // Terrain crop range written into SchedulerOptions.
    double terrain_range = 15.0;
    // True when goals keep the requested height across floors.
    bool is_multi_layer = false;
    // Distance at which the robot is treated as having reached the goal.
    double converge_dist = 0.5;
    // Distance below which a recorded path may be reused. 0 keeps robot_diameter / 2.
    double momentum_distance = 0.0;
    // World frame used by FAR TF. Empty is filled from the Costmap frame.
    std::string world_frame;
};

/**
 * @struct autonomy::planning::planner::far_planner::RoutePlannerOptions
 * @brief Safety, algorithm, and channel options for one FAR session.
 *
 * FarPlanner fills fields by assignment.
 */
struct RoutePlannerOptions {
    // Native geometry safety used to derive robot size when needed.
    autonomy::navigation::SafetyOptions safety;
    // Radius used to reproject a blocked goal into free space.
    double goal_adjust_radius = kDefaultGoalAdjustRadius;
    // Maximum consecutive cycles that may reuse a recorded path.
    unsigned momentum_threshold = kDefaultMomentumThreshold;
    // Sensor range written into SchedulerOptions.
    double sensor_range = 30.0;
    // Robot diameter; 0 keeps the radius-derived size used by small fixtures.
    double robot_diameter = 0.0;
    // Original FAR default.yaml is_static_env.
    bool is_static_env = true;
    // Scan, terrain, and odometry channel names.
    ScanHandlerOptions scan;
    // Graph control channel names.
    CommandOptions commands;
    // Encoded robot visibility-graph publication channel.
    std::string robot_vgraph_channel;
    // True to keep and publish the local navigation boundary.
    bool is_pub_boundary = false;
    // Local navigation boundary publication channel.
    std::string boundary_channel;
    // Voxel size written into SchedulerOptions.
    double voxel_dim = 0.15;
    // Terrain crop range written into SchedulerOptions.
    double terrain_range = 15.0;
    // True when goals keep the requested height across floors.
    bool is_multi_layer = false;
    // Distance at which the robot is treated as having reached the goal.
    double converge_dist = 0.5;
    // Distance below which a recorded path may be reused. 0 keeps robot_diameter / 2.
    double momentum_distance = 0.0;
    // World frame used by FAR TF and graph snapshots.
    std::string world_frame = "map";
};

/**
 * @brief Convert native Protobuf settings without losing explicit zero margins.
 * @param[in] options Optional scalar settings; omitted fields use documented defaults.
 * @return Validated settings; robot radius is subsequently derived from Costmap.
 * @throws std::invalid_argument Invalid clearance or zero capacity.
 * @throws std::length_error Capacity cannot be represented by this process.
 */
PlannerSettings ReadPlannerSettings(const proto::FarPlannerOptions& options);

/**
 * @brief Copy plugin settings into session options used by FarRoutePlanner.
 * @param[in] settings Validated plugin settings.
 * @return Session options with channel names and algorithm ranges filled.
 */
RoutePlannerOptions MakeRouteOptions(const PlannerSettings& settings);

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_OPTIONS_HPP_
