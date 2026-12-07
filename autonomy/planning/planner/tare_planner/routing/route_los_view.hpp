/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_los_view.hpp
 * @brief Immutable line-of-sight query and its geometry identity.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include "autonomy/planning/planner/tare_planner/routing/route_los_status.hpp"
#include "autonomy/common/navigation/grid_map.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Provenance-bound immutable LOS query view.
 * @details Its checker is produced by the shared planar swept-body and rolling
 * 3-D field adapter; generation identifies that immutable field snapshot.
 */
struct RouteLineOfSightView {
    // Alignment epoch of the measured geometry.
    std::uint64_t map_epoch = 0;

    // Planar route geometry revision.
    std::uint64_t geometry_revision = 0;

    // Immutable three-dimensional field generation.
    std::uint64_t field_generation = 0;

    // World frame of the query poses.
    std::string frame_id;

    // Check measured clearance between two world-frame poses.
    std::function<RouteLineOfSightStatus(const autonomy::navigation::Pose2d&,
                                         const autonomy::navigation::Pose2d&)>
        check;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
