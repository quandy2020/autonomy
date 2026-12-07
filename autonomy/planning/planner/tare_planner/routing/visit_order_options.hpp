/* Copyright 2026 The Openbot Authors. */
/**
 * @file visit_order_options.hpp
 * @brief Candidate and optimization bounds for visit ordering.
 */
#pragma once

#include <cstddef>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Bounded directed visit-order improvement policy.
 */
struct VisitOrderOptimizerOptions {
    // Hard candidate limit per call.
    std::size_t maximum_nodes = 128;

    // Maximum candidates solved by exact directed Held-Karp (<=18).
    std::size_t exact_maximum_nodes =
        12;

    // Whether larger feasible orders are improved by reversal.
    bool use_two_opt = true;

    // Hard limit on order-improvement passes.
    std::size_t improvement_iterations =
        16;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
