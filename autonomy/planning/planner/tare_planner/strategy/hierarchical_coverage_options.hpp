/* Copyright 2026 The Openbot Authors. */
/**
 * @file hierarchical_coverage_options.hpp
 * @brief Policy and work bounds for hierarchical exploration.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include "autonomy/planning/planner/tare_planner/routing/momentum_tracker_options.hpp"
#include "autonomy/planning/planner/tare_planner/routing/visit_order_options.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_options.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_sampling_options.hpp"
#include "autonomy/common/navigation/reachability.hpp"
#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Coverage selection costs, capabilities and per-page work limits.
 */
struct HierarchicalCoverageOptions {
    // Global region side length, in meters.
    double region_size = 4;

    // Dense local selection radius, in meters.
    double local_radius = 5;

    // Maximum interval before a fair selection, in seconds.
    double fairness_interval =
        10;

    // Maximum reuse age of a completed proof, in seconds.
    double sweep_max_age =
        30;

    // Maximum viewpoints in a local coverage route.
    std::size_t local_views =
        5;

    // Seeded cover-set variants compared using Vista route length.
    std::size_t local_selection_attempts =
        1;

    // Minimum useful normalized surface increment per local view.
    double minimum_incremental_surface_gain =
        0.01;

    // Minimum useful normalized frontier increment per local view.
    double minimum_incremental_frontier_gain =
        0.01;

    // Near-best utility ratio eligible for seeded diversification.
    double local_diversification_ratio =
        0.9;

    // Stable base seed; each local attempt uses the next seed.
    std::uint64_t local_diversification_seed =
        0;

    // Maximum regional representatives routed in one page.
    std::size_t maximum_global_views =
        128;

    // Static session policy; frontier requirements and fair
    // scheduling agree.
    bool use_frontier_points =
        true;

    // Bias only remote relocation ordering from measured motion.
    bool use_momentum =
        false;

    // Measured displacement hysteresis.
    MomentumTrackerOptions momentum;

    // Directed FAR visit-order improvement limits.
    VisitOrderOptimizerOptions
        route_optimization;

    // Required input mode.
    perception::SensorMode mode =
        perception::SensorMode::kRgbdOnly;

    // Footprint and geometric clearance policy.
    autonomy::navigation::SafetyOptions
        safety;

    // Enumeration and prediction work budgets.
    ViewpointSamplingOptions
        sampling;

    // Optional measured 3-D execution-clearance cache.
    std::optional<RollingViewpointFieldOptions>
        rolling_field;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
