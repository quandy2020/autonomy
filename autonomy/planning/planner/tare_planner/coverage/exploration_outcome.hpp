/* Copyright 2026 The Openbot Authors. */
/**
 * @file exploration_outcome.hpp
 * @brief Exploration-stage terminal outcomes.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Exploration-stage terminal outcomes.
 */
enum class ExplorationOutcome {
    // Coverage and evidence gates confirmed completion.
    kCompleted,

    // The task reached its execution budget with work remaining.
    kPartialBudget,

    // Required observation evidence is incomplete.
    kIncompleteObservation,

    // No executable observation viewpoint could be found.
    kNoReachableView,

    // The owner canceled exploration.
    kCanceled,

    // Localization could not support the task.
    kFailedLocalization,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
