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
 * @file map_handler_params.hpp
 * @brief MapHandler algorithm parameters.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_MAP_HANDLER_PARAMS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_MAP_HANDLER_PARAMS_HPP_

#include "autonomy/planning/planner/far_planner/scheduler/scheduler_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::MapHandlerParams
 * @brief Sensor range, cell size, and grid extents used by MapHandler.
 */
class MapHandlerParams {
public:
    /**
     * @brief Construct parameters with zeroed numeric fields.
     */
    MapHandlerParams();

    /**
     * @brief Fill map-grid thresholds from master parameters.
     *
     * Cell height is floor height divided by 2.5. Height voxel size is twice
     * the master voxel dimension.
     *
     * @param[in] scheduler_options Scheduler yaml-aligned parameters.
     */
    void Load(const SchedulerOptions& scheduler_options);

    /** @return Sensor range used to size the neighbor window. */
    float SensorRange() const { return sensor_range_; }
    /** @param[in] value Sensor range used to size the neighbor window. */
    void SetSensorRange(float value) { sensor_range_ = value; }

    /** @return Floor height used as the vertical map extent. */
    float FloorHeight() const { return floor_height_; }
    /** @param[in] value Floor height used as the vertical map extent. */
    void SetFloorHeight(float value) { floor_height_ = value; }

    /** @return Horizontal cell length of the world cloud grid. */
    float CellLength() const { return cell_length_; }
    /** @param[in] value Horizontal cell length of the world cloud grid. */
    void SetCellLength(float value) { cell_length_ = value; }

    /** @return Vertical cell height of the world cloud grid. */
    float CellHeight() const { return cell_height_; }
    /** @param[in] value Vertical cell height of the world cloud grid. */
    void SetCellHeight(float value) { cell_height_ = value; }

    /** @return Maximum horizontal length of the world cloud grid. */
    float GridMaxLength() const { return grid_max_length_; }
    /** @param[in] value Maximum horizontal length of the world cloud grid. */
    void SetGridMaxLength(float value) { grid_max_length_ = value; }

    /** @return Maximum vertical height of the world cloud grid. */
    float GridMaxHeight() const { return grid_max_height_; }
    /** @param[in] value Maximum vertical height of the world cloud grid. */
    void SetGridMaxHeight(float value) { grid_max_height_ = value; }

    /** @return Height residual used by terrain flood fill. */
    float HeightVoxelDim() const { return height_voxel_dim_; }
    /** @param[in] value Height residual used by terrain flood fill. */
    void SetHeightVoxelDim(float value) { height_voxel_dim_ = value; }

private:
    float sensor_range_ = 0.f;
    float floor_height_ = 0.f;
    float cell_length_ = 0.f;
    float cell_height_ = 0.f;
    float grid_max_length_ = 0.f;
    float grid_max_height_ = 0.f;
    float height_voxel_dim_ = 0.f;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_MAP_HANDLER_PARAMS_HPP_
