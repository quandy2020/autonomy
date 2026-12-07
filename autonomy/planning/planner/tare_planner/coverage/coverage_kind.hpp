/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_kind.hpp
 * @brief Independent observation requirement categories.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Independently normalized observation categories.
 */
enum class CoverageKind {
    // Free-to-unknown boundary requirement.
    kFrontier,

    // Measured surface requirement.
    kSurface,

    // Directional observation requirement.
    kDirection,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
