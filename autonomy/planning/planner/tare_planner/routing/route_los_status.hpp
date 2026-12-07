/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_los_status.hpp
 * @brief Result of a measured route line-of-sight check.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Explicit result of a shared measured-geometry LOS query.
 */
enum class RouteLineOfSightStatus {
    kVisible,
    kBlocked,
    kUnavailable,
    kCanceled,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
