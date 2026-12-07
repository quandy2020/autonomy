/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_field_query.hpp
 * @brief Measured result of a robot body clearance query.
 */
#pragma once

#include <cstddef>
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_eligibility.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Result of checking one robot body column.
 */
struct ViewpointFieldQuery {
    ViewpointFieldEligibility eligibility =
        ViewpointFieldEligibility::kOutsideWindow;

    // Unknown voxels intersecting the queried body column.
    std::size_t unknown_voxels = 0;

    // Occupied voxels intersecting the queried body column.
    std::size_t occupied_voxels = 0;

    /**
     * @brief Whether the complete queried body column is measured free.
     */
    bool eligible() const {
        return eligibility == ViewpointFieldEligibility::kEligible;
    }
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
