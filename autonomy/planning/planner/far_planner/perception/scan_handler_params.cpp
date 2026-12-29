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
 * @file scan_handler_params.cpp
 * @brief ScanHandler algorithm parameters (implementation).
 */

#include "autonomy/planning/planner/far_planner/perception/scan_handler_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

ScanHandlerParams::ScanHandlerParams() = default;

void ScanHandlerParams::Load(const SchedulerOptions& scheduler_options, float floor_height) {
    terrain_range_ = scheduler_options.terrain_range;
    voxel_size_ = scheduler_options.voxel_dim;
    ceil_height_ = floor_height;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
