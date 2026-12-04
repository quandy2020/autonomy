/* Copyright 2026 The Openbot Authors. */
/**
 * @file far_contour_detector.hpp
 * @brief Pixel-domain contour detector ported from CMU FAR.
 * @details Mirrors `ContourDetector::BuildTerrainImgAndExtractContour`: a local
 *          occupancy image is built around the robot, inflated, resized and
 *          blurred, then passed through `findContours`, `approxPolyDP` and the
 *          topology filter that drops contours not enclosing the robot.
 */
#pragma once

#include <vector>

#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/vista/visibility_graph.hpp"

namespace autonomy::planning::planner::vista {

/** @brief FAR `ContourDetectParams` expressed as native options. */
struct FarContourDetectorOptions {
    double sensor_range = 20.0;  ///< Half-width of the local image, metres.
    double voxel_size = 0.1;  ///< Image pixel size before resizing, metres.
    double resize_ratio = 3.0;  ///< `kRatio` used by FAR.
    int threshold_value = 3;  ///< `kThredValue` (dynamic environments only).
    int blur_size = 5;  ///< `kBlurSize` box filter width, resized pixels.
    bool static_environment = true;  ///< FAR `is_static_env`.
};

/** @brief FAR-compatible contour extraction over the native route map. */
class FarContourDetector {
public:
    /** @brief Validate the detector geometry once per planner instance. */
    explicit FarContourDetector(FarContourDetectorOptions options = {});

    /**
     * @brief Extract closed obstacle contours around the robot.
     * @param view Immutable map snapshot; occupied cells become image points.
     * @param robot Current robot pose; the image is centred on it.
     * @return Closed contours in world coordinates, robot-enclosing ones kept.
     */
    std::vector<ContourPolygon> Detect(const perception::MapReadView& view,
                                       const Pose2d& robot) const;

    /** @return Configured detector options. */
    const FarContourDetectorOptions& options() const { return options_; }

private:
    FarContourDetectorOptions options_;  ///< FAR contour detector parameters.
};

}  // namespace autonomy::planning::planner::vista
