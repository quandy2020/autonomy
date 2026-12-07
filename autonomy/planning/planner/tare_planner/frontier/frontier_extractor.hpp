/* Copyright 2026 The Openbot Authors. */
/**
 * @file frontier_extractor.hpp
 * @brief Connected frontier requirement extraction.
 */
#pragma once

#include <automsgs/msgs/geometry_msgs/polygon.pb.h>

#include <cstddef>
#include <optional>
#include <vector>

#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

#include "autonomy/planning/planner/tare_planner/frontier/frontier_window.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Extracts stable frontier units after connected-component filtering.
 */
class FrontierExtractor
{
public:
    /**
     * @brief Extract measured-volume frontiers or use a planar grid when no
     * volume is supplied.
     * @param[in] map Immutable occupancy snapshot.
     * @param[in] observation_height Target height of planar frontiers in
     *     meters.
     * @param[in] allowed_region Optional broad-phase task bounds.
     * @param[in] minimum_cluster_size Minimum number of samples in an accepted
     *     cluster.
     * @param[in] allowed_polygon Optional exact inclusion boundary.
     * @param[in] no_go_areas Closed polygons excluded from the task.
     * @param[in] cluster_tolerance_m Maximum separation for connecting nearby
     *     frontier samples.
     * @param[in] window Optional robot-centered crop applied before 3-D
     *     filtering.
     * @return Stable frontier coverage requirements within the accepted domain.
     */
    std::vector<CoverageUnit> Extract(
        const MapReadView& map, double observation_height = .5,
        const std::optional<Bounds2d>& allowed_region = {},
        std::size_t minimum_cluster_size = 1,
        const std::optional<::automsgs::msgs::geometry_msgs::Polygon>&
            allowed_polygon = {},
        const std::vector<::automsgs::msgs::geometry_msgs::Polygon>&
            no_go_areas = {},
        double cluster_tolerance_m = 1,
        const std::optional<FrontierWindow>& window = {}) const;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
