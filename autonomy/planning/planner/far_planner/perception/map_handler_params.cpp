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
 * @file map_handler_params.cpp
 * @brief MapHandler algorithm parameters (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/map_handler_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

MapHandlerParams::MapHandlerParams() = default;

void MapHandlerParams::Load(const SchedulerOptions& scheduler_options) {
    floor_height_ = scheduler_options.floor_height;
    cell_length_ = scheduler_options.cell_length;
    grid_max_length_ = scheduler_options.grid_max_length;
    grid_max_height_ = scheduler_options.grid_max_height;
    height_voxel_dim_ = scheduler_options.voxel_dim * 2.0f;
    cell_height_ = floor_height_ / 2.5f;
    sensor_range_ = scheduler_options.sensor_range;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
