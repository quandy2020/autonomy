/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_field_eligibility.hpp
 * @brief Clearance evidence outcome for a robot body column.
 */
#pragma once

#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Fail-closed result of checking one executable viewpoint column.
 */
enum class ViewpointFieldEligibility : std::uint8_t {
    kEligible = 0,
    kEpochMismatch,
    kGeometryRevisionMismatch,
    kFrameMismatch,
    kOutsideWindow,
    kUnknownClearance,
    kOccupiedClearance,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
