/* Copyright 2026 The Openbot Authors. */
/**
 * @file acquisition_keypose_options.hpp
 * @brief Spacing and capacity limits for retained acquisition keyposes.
 */
#pragma once

#include <cstddef>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Configuration for bounded acquisition-keypose retention.
 */
struct AcquisitionKeyposeLedgerOptions {
    // Minimum XY distance from every retained keypose.
    double minimum_spacing =
        1.0;

    // Maximum retained immutable records.
    std::size_t maximum_entries =
        4096;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
