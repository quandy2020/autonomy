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
 * @file options.cpp
 * @brief Proto conversion and session-option assembly for the native planner.
 */

#include "autonomy/planning/planner/far_planner/options.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

#include "autonomy/common/navigation/grid_map.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

PlannerSettings ReadPlannerSettings(const proto::FarPlannerOptions& options) {
    PlannerSettings settings;
    if (options.has_maximum_cells()) {
        if (options.maximum_cells() > std::numeric_limits<std::size_t>::max()) {
            throw std::length_error("FAR map capacity exceeds addressable size");
        }
        settings.maximum_cells = static_cast<std::size_t>(options.maximum_cells());
    }
    if (!settings.maximum_cells) {
        throw std::invalid_argument("FAR map capacity must be positive");
    }
    if (options.has_horizontal_margin()) {
        settings.safety.horizontal_margin = options.horizontal_margin();
    }
    if (options.has_robot_height()) {
        settings.safety.robot_height = options.robot_height();
    }
    if (options.has_vertical_margin()) {
        settings.safety.vertical_margin = options.vertical_margin();
    }
    if (options.has_max_floor_step()) {
        settings.safety.max_floor_step = options.max_floor_step();
    }
    if (options.has_costmap_footprint_inflated()) {
        settings.costmap_footprint_inflated = options.costmap_footprint_inflated();
    }
    if (options.has_goal_adjust_radius()) {
        if (options.goal_adjust_radius() < 0 || !std::isfinite(options.goal_adjust_radius())) {
            throw std::invalid_argument("FAR goal adjust radius must be finite and non-negative");
        }
        settings.goal_adjust_radius = options.goal_adjust_radius();
    }
    if (options.has_momentum_threshold()) {
        settings.momentum_threshold = options.momentum_threshold();
    }
    if (options.has_allow_unknown()) {
        settings.safety.allow_unknown = options.allow_unknown();
    }
    if (options.has_terrain_cloud_channel()) {
        settings.terrain_cloud_channel = options.terrain_cloud_channel();
    }
    if (options.has_scan_cloud_channel()) {
        settings.scan_cloud_channel = options.scan_cloud_channel();
    }
    if (options.has_rgbd_cloud_channel()) {
        settings.rgbd_cloud_channel = options.rgbd_cloud_channel();
    }
    if (options.has_local_terrain_cloud_channel()) {
        settings.local_terrain_cloud_channel = options.local_terrain_cloud_channel();
    }
    if (options.has_decoded_graph_channel()) {
        settings.decoded_graph_channel = options.decoded_graph_channel();
    }
    if (options.has_reset_graph_channel()) {
        settings.reset_graph_channel = options.reset_graph_channel();
    }
    if (options.has_update_graph_channel()) {
        settings.update_graph_channel = options.update_graph_channel();
    }
    if (options.has_attemptable_channel()) {
        settings.attemptable_channel = options.attemptable_channel();
    }
    if (options.has_odom_channel()) {
        settings.odom_channel = options.odom_channel();
    }
    if (options.has_robot_vgraph_channel()) {
        settings.robot_vgraph_channel = options.robot_vgraph_channel();
    }
    if (options.has_is_static_env()) {
        settings.is_static_env = options.is_static_env();
    }
    if (options.has_robot_dim()) {
        if (!std::isfinite(options.robot_dim()) || options.robot_dim() <= 0) {
            throw std::invalid_argument("FAR robot_dim must be finite and positive");
        }
        settings.robot_diameter = options.robot_dim();
    }
    if (options.has_sensor_range()) {
        if (!std::isfinite(options.sensor_range()) || options.sensor_range() <= 0) {
            throw std::invalid_argument("FAR sensor range must be finite and positive");
        }
        settings.sensor_range = options.sensor_range();
    }
    if (options.has_ceil_height()) {
        if (!std::isfinite(options.ceil_height()) || options.ceil_height() <= 0) {
            throw std::invalid_argument("FAR ceil height must be finite and positive");
        }
        settings.ceil_height = options.ceil_height();
    }
    if (options.has_is_pub_boundary()) {
        settings.is_pub_boundary = options.is_pub_boundary();
    }
    if (options.has_boundary_channel()) {
        settings.boundary_channel = options.boundary_channel();
    }
    if (options.has_voxel_dim()) {
        if (!std::isfinite(options.voxel_dim()) || options.voxel_dim() <= 0) {
            throw std::invalid_argument("FAR voxel_dim must be finite and positive");
        }
        settings.voxel_dim = options.voxel_dim();
    }
    if (options.has_terrain_range()) {
        if (!std::isfinite(options.terrain_range()) || options.terrain_range() <= 0) {
            throw std::invalid_argument("FAR terrain_range must be finite and positive");
        }
        settings.terrain_range = options.terrain_range();
    }
    if (options.has_is_multi_layer()) {
        settings.is_multi_layer = options.is_multi_layer();
    }
    if (options.has_converge_dist()) {
        if (!std::isfinite(options.converge_dist()) || options.converge_dist() <= 0) {
            throw std::invalid_argument("FAR converge_dist must be finite and positive");
        }
        settings.converge_dist = options.converge_dist();
    }
    if (options.has_momentum_distance()) {
        if (!std::isfinite(options.momentum_distance()) || options.momentum_distance() < 0) {
            throw std::invalid_argument("FAR momentum_distance must be finite and non-negative");
        }
        settings.momentum_distance = options.momentum_distance();
    }
    if (options.has_world_frame()) {
        settings.world_frame = options.world_frame();
    }
    auto validation_map = std::make_shared<autonomy::navigation::GridMap>(1, 1, 1.0);
    autonomy::navigation::GeometrySafety validation(validation_map, settings.safety);
    return settings;
}

RoutePlannerOptions MakeRouteOptions(const PlannerSettings& settings) {
    RoutePlannerOptions route_options;
    route_options.safety = settings.safety;
    route_options.goal_adjust_radius = settings.goal_adjust_radius;
    route_options.momentum_threshold = settings.momentum_threshold;
    route_options.sensor_range = settings.sensor_range;
    route_options.scan.terrain_range = std::min(
        settings.terrain_range > 0.0 ? settings.terrain_range : 15.0, settings.sensor_range);
    route_options.scan.voxel_size = settings.voxel_dim > 0.0 ? settings.voxel_dim : 0.15;
    route_options.scan.ceil_height = settings.ceil_height;
    route_options.voxel_dim = route_options.scan.voxel_size;
    route_options.terrain_range = route_options.scan.terrain_range;
    route_options.is_multi_layer = settings.is_multi_layer;
    route_options.converge_dist = settings.converge_dist > 0.0 ? settings.converge_dist : 0.5;
    route_options.momentum_distance = settings.momentum_distance;
    route_options.world_frame = settings.world_frame.empty() ? "map" : settings.world_frame;
    route_options.robot_diameter =
        settings.robot_diameter > 0 ? settings.robot_diameter : kDefaultRobotDim;
    route_options.is_static_env = settings.is_static_env;
    route_options.scan.terrain_channel = settings.terrain_cloud_channel;
    route_options.scan.scan_channel = settings.scan_cloud_channel;
    route_options.scan.rgbd_channel = settings.rgbd_cloud_channel;
    route_options.scan.local_terrain_channel = settings.local_terrain_cloud_channel;
    route_options.scan.odom_channel = settings.odom_channel;
    route_options.commands.decoded_graph_channel = settings.decoded_graph_channel;
    route_options.commands.reset_graph_channel = settings.reset_graph_channel;
    route_options.commands.update_graph_channel = settings.update_graph_channel;
    route_options.commands.attemptable_channel = settings.attemptable_channel;
    route_options.robot_vgraph_channel = settings.robot_vgraph_channel;
    route_options.is_pub_boundary = settings.is_pub_boundary;
    route_options.boundary_channel = settings.boundary_channel;
    return route_options;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
