/* Copyright 2026 The Openbot Authors. */
/**
 * @file completion_decision.hpp
 * @brief Stable completion decision and diagnostic reason.
 */
#pragma once

#include <string>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Stable completion decision and diagnostic reason.
 */
struct CompletionDecision {
    // True after enough independent rounds confirm completion.
    bool complete = false;

    // Number of distinct consecutive accepted rounds.
    unsigned stable_rounds = 0;

    // Diagnostic explanation for the current decision.
    std::string reason;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
