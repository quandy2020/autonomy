/* Copyright 2026 The Openbot Authors. */
/**
 * @file return_outcome.hpp
 * @brief Return-to-home outcomes.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Return-to-home outcomes.
 */
enum class ReturnOutcome {
    // The caller did not request this operation.
    kNotRequested,

    // The return destination was confirmed.
    kReturned,

    // The requested return could not be confirmed.
    kReturnFailed,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
