/* Copyright 2026 The Openbot Authors. */
/**
 * @file surface_extractor.hpp
 * @brief Measured occupied/free face requirement extraction.
 */
#pragma once

#include <automsgs/msgs/geometry_msgs/polygon.pb.h>

#include <optional>
#include <vector>

#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
/**
 * @brief Extracts observed 3-D surface faces without treating unknown as free.
 */
class SurfaceExtractor
{
public:
    /**
     * @brief Find occupied voxel faces adjacent to measured free space.
     * @param[in] map Immutable occupancy snapshot.
     * @param[in] allowed_region Optional broad-phase task bounds.
     * @param[in] allowed_polygon Optional exact inclusion polygon.
     * @param[in] no_go_areas Closed polygons excluded from the task.
     * @return Stable surface requirements supported by compatible measured
     *     geometry.
     */
    std::vector<CoverageUnit> Extract(
        const MapReadView& map,
        const std::optional<Bounds2d>& allowed_region = {},
        const std::optional<::automsgs::msgs::geometry_msgs::Polygon>&
            allowed_polygon = {},
        const std::vector<::automsgs::msgs::geometry_msgs::Polygon>&
            no_go_areas = {}) const;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
