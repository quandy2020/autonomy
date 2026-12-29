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
 * @file contour_detect_params.hpp
 * @brief ContourDetector algorithm parameters.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_DETECT_PARAMS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_DETECT_PARAMS_HPP_

#include <memory>
#include <string>

#include "autonomy/common/macros.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::ContourDetectParams
 * @brief Image projection and contour-filter thresholds for ContourDetector.
 */
class ContourDetectParams {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(ContourDetectParams)

    /**
     * @brief Construct parameters with zeroed numeric fields.
     */
    ContourDetectParams();

    // Local sensor range used to size the occupancy image.
    float sensor_range;
    // Occupancy-image cell size.
    float voxel_dimension;
    // Upsample ratio applied before contour extraction.
    float resize_ratio;
    // Occupancy count that marks a cell as an obstacle.
    int threshold_value;
    // Box-filter kernel size on the resized image.
    int blur_size;
    // True to write the occupancy image to disk.
    bool is_save_image;
    // Directory used when `is_save_image` is true.
    std::string image_path;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_DETECT_PARAMS_HPP_
