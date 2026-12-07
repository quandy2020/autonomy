/* Copyright 2026 The Openbot Authors. */
/**
 * @file route_los_options.hpp
 * @brief Physical-body and work limits for route visibility checks.
 */
#pragma once

#include <cstddef>
#include "autonomy/common/navigation/reachability.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Fixed physical-body and bounded-work policy for route LOS checks.
 */
struct RouteLineOfSightViewProducerOptions {
    // Footprint and geometric clearance policy.
    autonomy::navigation::SafetyOptions safety;

    // Additional required clearance in meters.
    double clearance_reserve = 0;

    // Hard limit on sampled poses per query.
    std::size_t maximum_samples_per_check = 4096;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
