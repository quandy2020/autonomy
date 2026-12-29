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
 * @file lidar_model.hpp
 * @brief Coarse LiDAR field-of-view constants kept from the original FAR model.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_LIDAR_MODEL_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_LIDAR_MODEL_HPP_

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::LiDARModel
 * @brief Coarse LiDAR field-of-view constants kept from the original FAR model.
 */
class LiDARModel {
public:
    LiDARModel() = delete;

    // Horizontal field of view, degrees.
    static const int kHorizontalFieldOfView;
    // Vertical field of view, degrees.
    static const int kVerticalFieldOfView;
    // Horizontal angular resolution, degrees.
    static const float kHorizontalAngularResolution;
    // Vertical angular resolution, degrees.
    static const float kVerticalAngularResolution;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_LIDAR_MODEL_HPP_
