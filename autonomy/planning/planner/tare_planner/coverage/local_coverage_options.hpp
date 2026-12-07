/* Copyright 2026 The Openbot Authors. */
/**
 * @file local_coverage_options.hpp
 * @brief Admission thresholds and diversification for local cover sets.
 */
#pragma once

#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Bounded greedy set-cover policy for one local selection attempt.
 */
struct LocalCoverageSelectionOptions {
    /**
     * Minimum normalized incremental surface gain admitted after forced work.
     */
    double minimum_incremental_surface_gain = 0.01;
    /**
     * Minimum normalized incremental frontier gain admitted after forced work.
     */
    double minimum_incremental_frontier_gain = 0.01;
    /**
     * Utility ratio defining the near-best deterministic diversification pool.
     */
    double diversification_ratio = 0.9;
    /**
     * Stable seed selecting one member of each near-best pool.
     */
    std::uint64_t diversification_seed = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
