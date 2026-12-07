/* Copyright 2026 The Openbot Authors. */
/**
 * @file exploration_result.hpp
 * @brief Combined exploration, return and persistence outcome.
 */
#pragma once

#include "autonomy/planning/planner/tare_planner/coverage/exploration_outcome.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/return_outcome.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/map_save_outcome.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Combined exploration, return and persistence outcome.
 */
struct ExplorationResult {
    // Terminal exploration outcome.
    ExplorationOutcome exploration = ExplorationOutcome::kIncompleteObservation;

    // Outcome of the requested return leg.
    ReturnOutcome returned = ReturnOutcome::kNotRequested;

    // Outcome of the requested map save.
    MapSaveOutcome saved = MapSaveOutcome::kNotRequested;
    /**
     * @brief Check the terminal result against the caller’s required
     * operations.
     * @param[in] require_return Whether a successful return is mandatory.
     * @param[in] require_save Whether a successful map save is mandatory.
     * @return True if exploration completed and all required operations
     * succeeded.
     */
    bool Success(bool require_return, bool require_save) const {
        return exploration == ExplorationOutcome::kCompleted &&
            (!require_return || returned == ReturnOutcome::kReturned) &&
            (!require_save || saved == MapSaveOutcome::kSaved);
    }
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
