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
 * @file lidar_model.cpp
 * @brief Coarse LiDAR field-of-view constants (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/lidar_model.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

const int LiDARModel::kHorizontalFieldOfView = 360;
const int LiDARModel::kVerticalFieldOfView = 31;
const float LiDARModel::kHorizontalAngularResolution = 0.2f;
const float LiDARModel::kVerticalAngularResolution = 2.0f;

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
