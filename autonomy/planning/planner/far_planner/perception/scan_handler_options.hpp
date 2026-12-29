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
 * @file scan_handler_options.hpp
 * @brief Scan, terrain, and odometry channel options.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_OPTIONS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_OPTIONS_HPP_

#include <string>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @struct autonomy::planning::planner::far_planner::ScanHandlerOptions
 * @brief Session ranges and Autolink channels used by ScanHandlerAdapter.
 *
 * Fields stay public because FarPlanner and FarRoutePlanner fill them by
 * assignment. An empty channel disables that subscription.
 */
struct ScanHandlerOptions {
    // Terrain crop range copied into SchedulerOptions.
    double terrain_range = 15.0;
    // Voxel size copied into SchedulerOptions.
    double voxel_size = 0.15;
    // Floor height copied into SchedulerOptions.
    double ceil_height = 2.5;
    // Surrounding terrain cloud channel.
    std::string terrain_channel;
    // Current scan cloud channel.
    std::string scan_channel;
    // Unused RGB-D channel; kept so native settings still round-trip.
    std::string rgbd_channel;
    // Local terrain cloud channel used in dynamic environments.
    std::string local_terrain_channel;
    // Odometry channel.
    std::string odom_channel;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_OPTIONS_HPP_
