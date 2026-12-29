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
 * @file scan_handler_params.hpp
 * @brief ScanHandler algorithm parameters.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_PARAMS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_PARAMS_HPP_

#include "autonomy/planning/planner/far_planner/scheduler/scheduler_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::ScanHandlerParams
 * @brief Voxel size and local range used by ScanHandler.
 */
class ScanHandlerParams {
public:
    /**
     * @brief Construct parameters with zeroed numeric fields.
     */
    ScanHandlerParams();

    /**
     * @brief Fill scan-grid thresholds from master parameters.
     *
     * Ceiling height reuses the map floor height so the scan volume matches
     * the world cloud grid.
     *
     * @param[in] scheduler_options Scheduler yaml-aligned parameters.
     * @param[in] floor_height Floor height copied from MapHandlerParams.
     */
    void Load(const SchedulerOptions& scheduler_options, float floor_height);

    /** @return Horizontal range of the scan voxel grid. */
    float TerrainRange() const { return terrain_range_; }
    /** @param[in] value Horizontal range of the scan voxel grid. */
    void SetTerrainRange(float value) { terrain_range_ = value; }

    /** @return Voxel size of the scan grid. */
    float VoxelSize() const { return voxel_size_; }
    /** @param[in] value Voxel size of the scan grid. */
    void SetVoxelSize(float value) { voxel_size_ = value; }

    /** @return Vertical half-extent of the scan voxel grid. */
    float CeilHeight() const { return ceil_height_; }
    /** @param[in] value Vertical half-extent of the scan voxel grid. */
    void SetCeilHeight(float value) { ceil_height_ = value; }

private:
    float terrain_range_ = 0.f;
    float voxel_size_ = 0.f;
    float ceil_height_ = 0.f;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_SCAN_HANDLER_PARAMS_HPP_
