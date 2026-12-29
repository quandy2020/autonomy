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
 * @file terrain_planner_params.hpp
 * @brief TerrainPlanner algorithm parameters.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_PLANNER_PARAMS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_PLANNER_PARAMS_HPP_

#include <string>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::TerrainPlannerParams
 * @brief Local terrain-grid size, inflate radius, and visualization frame.
 */
class TerrainPlannerParams {
public:
    /**
     * @brief Construct parameters with an empty frame and zeroed numeric fields.
     */
    TerrainPlannerParams();

    /** @return World frame used by the local terrain planner. */
    const std::string& WorldFrame() const { return world_frame_; }
    /** @param[in] value World frame used by the local terrain planner. */
    void SetWorldFrame(const std::string& value) { world_frame_ = value; }

    /** @return Cylinder radius used to restrict the A* search. */
    float Radius() const { return radius_; }
    /** @param[in] value Cylinder radius used to restrict the A* search. */
    void SetRadius(float value) { radius_ = value; }

    /** @return Voxel size of the local terrain grid. */
    float VoxelSize() const { return voxel_size_; }
    /** @param[in] value Voxel size of the local terrain grid. */
    void SetVoxelSize(float value) { voxel_size_ = value; }

    /** @return Occupancy inflate radius, in cells. */
    int InflateSize() const { return inflate_size_; }
    /** @param[in] value Occupancy inflate radius, in cells. */
    void SetInflateSize(int value) { inflate_size_ = value; }

private:
    std::string world_frame_;
    float radius_ = 0.f;
    float voxel_size_ = 0.f;
    int inflate_size_ = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_TERRAIN_PLANNER_PARAMS_HPP_
