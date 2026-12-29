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
 * @file contour_detect_params.cpp
 * @brief ContourDetector algorithm parameters (implementation).
 */

#include "autonomy/planning/planner/far_planner/contour/contour_detect_params.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

ContourDetectParams::ContourDetectParams()
    : sensor_range(0.f),
      voxel_dimension(0.f),
      resize_ratio(0.f),
      threshold_value(0),
      blur_size(0),
      is_save_image(false) {}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
