/* Copyright 2026 The Openbot Authors. */
/**
 * @file frontier_disposition.hpp
 * @brief Scheduling disposition of a frontier requirement.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Current scheduling disposition of one frontier requirement.
 */
enum class FrontierDisposition {
    // The frontier awaits observation or an executable candidate.
    kPending,

    // The candidate must wait until its retry deadline.
    kTemporarilyBlocked,

    // The current route geometry could not reach the frontier.
    kUnreachable,

    // The measured ledger confirmed the frontier requirement.
    kConfirmed,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
