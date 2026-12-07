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
 * @class autonomy::planning::planner::far_planner::ContourDetector
 * @file contour_detector.hpp
 * @brief Pixel-domain contour detector ported from CMU FAR.
 * @details Mirrors `ContourDetector::BuildTerrainImgAndExtractContour`: a local
 *          occupancy image is built around the robot, inflated, resized and
 *          blurred, then passed through `findContours`, `approxPolyDP` and the
 *          topology filter that drops contours not enclosing the robot.
 */
#pragma once

#include <vector>

#include "autolink/common/macros.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief FAR `ContourDetectParams` expressed as native options.
 */
struct ContourDetectorOptions {
    // Half-width of the local image, metres.
    double sensor_range = 20.0;

    // Image pixel size before resizing, metres.
    double voxel_size = 0.1;

    // `kRatio` used by FAR.
    double resize_ratio = 3.0;

    // `kThredValue` (dynamic environments only).
    int threshold_value = 3;

    // `kBlurSize` box filter width, resized pixels.
    int blur_size = 5;

    // FAR `is_static_env`.
    bool static_environment = true;
};

/**
 * @brief FAR-compatible contour extraction over the native route map.
 */
class ContourDetector {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTOLINK_SHARED_PTR_DEFINITIONS(ContourDetector)

    /**
     * @brief Constructor with default options.
     * @param[in] options FAR contour detector parameters.
     */
    explicit ContourDetector(ContourDetectorOptions options = {});

    /**
     * @brief Extract robot-centered obstacle contours from a rasterized map.
     * @param[in] view Immutable occupancy map view.
     * @param[in] robot Robot pose in the map frame, used to center the image.
     * @param[in] extra_occupied Additional occupied sample positions in the map frame.
     * @return Closed contours that survive the detector topology filter.
     */
    std::vector<ContourPolygon> Detect(
        const perception::MapReadView& view, const Pose2d& robot,
        const std::vector<Pose2d>& extra_occupied = {}) const;

    /**
     * @brief Return configured detector options.
     * @return Configured detector options.
     */
    const ContourDetectorOptions& options() const { return options_; }

private:

    // FAR contour detector parameters.
    ContourDetectorOptions options_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
