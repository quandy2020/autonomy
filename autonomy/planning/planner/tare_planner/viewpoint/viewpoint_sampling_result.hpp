/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_sampling_result.hpp
 * @brief Accepted viewpoints and resumable sampling cursor.
 */
#pragma once

#include <cstddef>
#include <vector>
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Page progress; a limited or canceled page is never a whole sweep
 * proof.
 */
struct ViewpointSamplingResult {
    // Reachable views with positive marginal gain.
    std::vector<Viewpoint>
        candidates;

    // A sweep enumerated the entire domain starting at zero.
    bool exhaustive =
        false;

    // Work budget ended before the domain was exhausted.
    bool limited =
        false;

    // This page reached the end of the candidate domain.
    bool finished =
        false;

    // Whether preparation or enumeration was canceled.
    bool canceled = false;

    // First unexamined slot, or domain size when the page reaches the end.
    std::size_t next_cursor =
        0;

    // Slots checked, including nonfree and unreachable ones.
    std::size_t examined =
        0;

    // Calls made to the visibility evaluator.
    std::size_t evaluated = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
